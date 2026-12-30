//! Multi-layer 3D voxel NavMesh planner (`VoxelNavMesh3D`).
//!
//! Solves two fundamental limitations of `GridMap25D`:
//! 1. **Stacked walkable surfaces & bridges over water**: each `(ix, iz)` column
//!    stores every unobstructed walkable `NavLayer` (e.g., lake surface at
//!    `y = 18` AND suspension bridge deck at `y = 48` AND tower top above it).
//! 2. **Thin fences & diagonal railings**: every neighbor transition verifies
//!    midpoint capsule clearance so `0.7`-stud diagonal rails never leak paths.

use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashMap, HashSet};
use std::path::Path;

use image::{Rgb, RgbImage};

use crate::nav::{Obb, PlanOptions, Waypoint};
use crate::project::Vec3;
use crate::world::TerrainVoxel;

const MAX_COLUMNS: usize = 90_000;
const LAYER_MERGE_EPS: f64 = 1.0;

#[derive(Debug, Clone, Copy, PartialEq)]
struct OrdF64(f64);

impl Eq for OrdF64 {}

impl PartialOrd for OrdF64 {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for OrdF64 {
    fn cmp(&self, other: &Self) -> Ordering {
        // Reverse ordering so BinaryHeap acts as a min-heap.
        other.0.partial_cmp(&self.0).unwrap_or(Ordering::Equal)
    }
}

/// One walkable (or swimmable / climbable) surface layer inside an `(ix, iz)` column.
#[derive(Debug, Clone)]
pub struct NavLayer {
    pub y: f64,
    pub swim: bool,
    pub climb: bool,
    pub platform: Option<String>,
    pub clearance_cost: f64,
}

/// Detected multi-rung Roblox ladder built from stacked thin `Part` rungs.
struct LadderVolume {
    min_x: f64,
    max_x: f64,
    min_z: f64,
    max_z: f64,
    min_y: f64,
    max_y: f64,
    cx: f64,
    cz: f64,
}

fn detect_part_rung_ladders(obbs: &[Obb]) -> Vec<LadderVolume> {
    let mut candidates: Vec<&Obb> = Vec::new();
    for obb in obbs {
        if obb.is_swept_ghost || obb.class_name == "TrussPart" {
            continue;
        }
        if obb.rot[4].abs() <= 0.90 {
            continue;
        }
        let thick_y = 2.0 * obb.hy;
        if !(0.05..=1.25).contains(&thick_y) {
            continue;
        }
        let sx = 2.0 * obb.hx;
        let sz = 2.0 * obb.hz;
        let thin_h = sx.min(sz);
        let long_h = sx.max(sz);
        if thin_h > 1.6 || !(1.5..=12.0).contains(&long_h) {
            continue;
        }
        candidates.push(obb);
    }

    // Cluster candidates whose horizontal centers (cx, cz) are within 1.2 studs.
    let mut clusters: Vec<Vec<&Obb>> = Vec::new();
    for rung in candidates {
        if let Some(cluster) = clusters.iter_mut().find(|cl| {
            let lead = cl[0];
            (rung.cx - lead.cx).hypot(rung.cz - lead.cz) <= 1.2
        }) {
            cluster.push(rung);
        } else {
            clusters.push(vec![rung]);
        }
    }

    let mut volumes = Vec::new();
    for mut cluster in clusters {
        if cluster.len() < 3 {
            continue;
        }
        cluster.sort_by(|a, b| a.cy.total_cmp(&b.cy));
        let mut chain_start = 0usize;
        for i in 1..=cluster.len() {
            let split = if i == cluster.len() {
                true
            } else {
                let gap = cluster[i].cy - cluster[i - 1].cy;
                !(0.4..=2.25).contains(&gap)
            };
            if split {
                let chain = &cluster[chain_start..i];
                if chain.len() >= 3 {
                    let min_cy = chain.first().unwrap().cy;
                    let max_cy = chain.last().unwrap().cy;
                    if max_cy - min_cy >= 2.8 {
                        let mut min_x = f64::INFINITY;
                        let mut max_x = f64::NEG_INFINITY;
                        let mut min_z = f64::INFINITY;
                        let mut max_z = f64::NEG_INFINITY;
                        let mut min_y = f64::INFINITY;
                        let mut max_y = f64::NEG_INFINITY;
                        let mut sum_x = 0.0;
                        let mut sum_z = 0.0;
                        for r in chain {
                            min_x = min_x.min(r.aabb_min_x);
                            max_x = max_x.max(r.aabb_max_x);
                            min_z = min_z.min(r.aabb_min_z);
                            max_z = max_z.max(r.aabb_max_z);
                            min_y = min_y.min(r.aabb_min_y);
                            max_y = max_y.max(r.aabb_max_y);
                            sum_x += r.cx;
                            sum_z += r.cz;
                        }
                        let inv = 1.0 / chain.len() as f64;
                        volumes.push(LadderVolume {
                            min_x,
                            max_x,
                            min_z,
                            max_z,
                            min_y: min_y - 1.5,
                            max_y: max_y + 2.5,
                            cx: sum_x * inv,
                            cz: sum_z * inv,
                        });
                    }
                }
                chain_start = i;
            }
        }
    }
    volumes
}

/// Multi-layer 3D voxel NavMesh built from world `Obb`s and `TerrainVoxel` water.
pub struct VoxelNavMesh3D {
    pub origin_x: f64,
    pub origin_z: f64,
    pub cell_size: f64,
    pub nx: usize,
    pub nz: usize,
    pub columns: Vec<Vec<NavLayer>>,
    buckets: Vec<Vec<usize>>,
    obbs: Vec<Obb>,
    agent_radius: f64,
    step_height: f64,
    jump_height: f64,
    double_jump_height: f64,
    allow_double_jump: bool,
    head_height: f64,
    max_drop: f64,
}

impl VoxelNavMesh3D {
    pub fn build(
        obbs: Vec<Obb>,
        water_voxels: &[&TerrainVoxel],
        bounds_min: (f64, f64),
        bounds_max: (f64, f64),
        opts: &PlanOptions,
    ) -> Self {
        let (min_x, min_z) = bounds_min;
        let (max_x, max_z) = bounds_max;
        let span_x = (max_x - min_x).max(1.0);
        let span_z = (max_z - min_z).max(1.0);

        // Adaptively widen cell_size only if the requested area would exceed MAX_COLUMNS.
        let mut cell_size = opts.cell_size.clamp(0.75, 6.0);
        while ((span_x / cell_size).ceil() as usize).max(1)
            * ((span_z / cell_size).ceil() as usize).max(1)
            > MAX_COLUMNS
        {
            cell_size *= 1.25;
        }

        let nx = ((span_x / cell_size).ceil() as usize).max(1);
        let nz = ((span_z / cell_size).ceil() as usize).max(1);
        let total = nx * nz;

        let mut buckets: Vec<Vec<usize>> = vec![Vec::new(); total];
        let pad = opts.agent_radius + 0.25;
        for (oi, obb) in obbs.iter().enumerate() {
            if obb.is_swept_ghost {
                continue;
            }
            let ix0 = (((obb.aabb_min_x - pad - min_x) / cell_size).floor() as isize)
                .clamp(0, nx as isize - 1) as usize;
            let ix1 = (((obb.aabb_max_x + pad - min_x) / cell_size).floor() as isize)
                .clamp(0, nx as isize - 1) as usize;
            let iz0 = (((obb.aabb_min_z - pad - min_z) / cell_size).floor() as isize)
                .clamp(0, nz as isize - 1) as usize;
            let iz1 = (((obb.aabb_max_z + pad - min_z) / cell_size).floor() as isize)
                .clamp(0, nz as isize - 1) as usize;
            for iz in iz0..=iz1 {
                let row = iz * nx;
                for ix in ix0..=ix1 {
                    buckets[row + ix].push(oi);
                }
            }
        }

        let mut columns: Vec<Vec<NavLayer>> = vec![Vec::new(); total];
        for iz in 0..nz {
            let cz = min_z + (iz as f64 + 0.5) * cell_size;
            let row = iz * nx;
            for ix in 0..nx {
                let cx = min_x + (ix as f64 + 0.5) * cell_size;
                let cands = &buckets[row + ix];
                if cands.is_empty() {
                    continue;
                }
                let mut tops: Vec<(f64, Option<String>)> = Vec::new();
                for &oi in cands {
                    let obb = &obbs[oi];
                    if let Some(ty) = obb.top_y_at(cx, cz) {
                        let plat = obb.velocity.as_ref().map(|_| obb.path.clone());
                        tops.push((ty, plat));
                    }
                }
                if tops.is_empty() {
                    continue;
                }
                tops.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(Ordering::Equal));

                let mut layers: Vec<NavLayer> = Vec::new();
                for (ty, plat) in tops {
                    if let Some(last) = layers.last_mut() {
                        if (ty - last.y).abs() < LAYER_MERGE_EPS {
                            if ty > last.y {
                                last.y = ty;
                                last.platform = plat;
                            }
                            continue;
                        }
                    }
                    let blocked = cands.iter().any(|&oi| {
                        obbs[oi].blocks_capsule(
                            cx,
                            cz,
                            ty,
                            opts.agent_radius,
                            opts.step_height,
                            opts.head_height,
                        )
                    });
                    if !blocked {
                        layers.push(NavLayer {
                            y: ty,
                            swim: false,
                            climb: false,
                            platform: plat,
                            clearance_cost: 0.0,
                        });
                    }
                }
                columns[row + ix] = layers;
            }
        }

        // Add climbable TrussPart ladder layers strictly inside the truss footprint
        // (never painting climb nodes in empty air beside the ladder).
        for obb in &obbs {
            if obb.class_name != "TrussPart" || obb.is_swept_ghost {
                continue;
            }
            let pad = 0.35;
            let mut truss_cells: Vec<(usize, usize)> = Vec::new();
            let ix0 = (((obb.aabb_min_x - pad - min_x) / cell_size).floor() as isize)
                .clamp(0, nx as isize - 1) as usize;
            let ix1 = (((obb.aabb_max_x + pad - min_x) / cell_size).floor() as isize)
                .clamp(0, nx as isize - 1) as usize;
            let iz0 = (((obb.aabb_min_z - pad - min_z) / cell_size).floor() as isize)
                .clamp(0, nz as isize - 1) as usize;
            let iz1 = (((obb.aabb_max_z + pad - min_z) / cell_size).floor() as isize)
                .clamp(0, nz as isize - 1) as usize;
            for iz in iz0..=iz1 {
                let cz = min_z + (iz as f64 + 0.5) * cell_size;
                if cz < obb.aabb_min_z - pad || cz > obb.aabb_max_z + pad {
                    continue;
                }
                for ix in ix0..=ix1 {
                    let cx = min_x + (ix as f64 + 0.5) * cell_size;
                    if cx < obb.aabb_min_x - pad || cx > obb.aabb_max_x + pad {
                        continue;
                    }
                    truss_cells.push((ix, iz));
                }
            }
            if truss_cells.is_empty() {
                let ix = (((obb.cx - min_x) / cell_size).floor() as isize).clamp(0, nx as isize - 1)
                    as usize;
                let iz = (((obb.cz - min_z) / cell_size).floor() as isize).clamp(0, nz as isize - 1)
                    as usize;
                truss_cells.push((ix, iz));
            }
            let mut ys = Vec::new();
            let mut y = obb.aabb_min_y;
            while y < obb.aabb_max_y - 0.5 {
                ys.push(y);
                y += 3.0;
            }
            ys.push(obb.aabb_max_y);
            for (ix, iz) in truss_cells {
                let col = &mut columns[iz * nx + ix];
                for &cy in &ys {
                    if let Some(existing) = col.iter_mut().find(|l| (l.y - cy).abs() < 1.0) {
                        if !existing.swim {
                            existing.climb = true;
                        }
                    } else {
                        col.push(NavLayer {
                            y: cy,
                            swim: false,
                            climb: true,
                            platform: None,
                            clearance_cost: 0.0,
                        });
                    }
                }
                col.sort_by(|a, b| a.y.partial_cmp(&b.y).unwrap_or(Ordering::Equal));
            }
        }

        // Detect and stamp classic Roblox Part-rung ladders as climbable volumes.
        for lad in detect_part_rung_ladders(&obbs) {
            let pad = 0.35;
            let mut lad_cells: Vec<(usize, usize)> = Vec::new();
            let ix0 = (((lad.min_x - pad - min_x) / cell_size).floor() as isize)
                .clamp(0, nx as isize - 1) as usize;
            let ix1 = (((lad.max_x + pad - min_x) / cell_size).floor() as isize)
                .clamp(0, nx as isize - 1) as usize;
            let iz0 = (((lad.min_z - pad - min_z) / cell_size).floor() as isize)
                .clamp(0, nz as isize - 1) as usize;
            let iz1 = (((lad.max_z + pad - min_z) / cell_size).floor() as isize)
                .clamp(0, nz as isize - 1) as usize;
            for iz in iz0..=iz1 {
                let cz = min_z + (iz as f64 + 0.5) * cell_size;
                if cz < lad.min_z - pad || cz > lad.max_z + pad {
                    continue;
                }
                for ix in ix0..=ix1 {
                    let cx = min_x + (ix as f64 + 0.5) * cell_size;
                    if cx < lad.min_x - pad || cx > lad.max_x + pad {
                        continue;
                    }
                    lad_cells.push((ix, iz));
                }
            }
            if lad_cells.is_empty() {
                let ix = (((lad.cx - min_x) / cell_size).floor() as isize).clamp(0, nx as isize - 1)
                    as usize;
                let iz = (((lad.cz - min_z) / cell_size).floor() as isize).clamp(0, nz as isize - 1)
                    as usize;
                lad_cells.push((ix, iz));
            }
            let mut ys = Vec::new();
            let mut y = lad.min_y;
            while y < lad.max_y - 0.5 {
                ys.push(y);
                y += 2.5;
            }
            ys.push(lad.max_y);
            for (ix, iz) in lad_cells {
                let col = &mut columns[iz * nx + ix];
                for &cy in &ys {
                    if let Some(existing) = col.iter_mut().find(|l| (l.y - cy).abs() < 1.0) {
                        if !existing.swim {
                            existing.climb = true;
                        }
                    } else {
                        col.push(NavLayer {
                            y: cy,
                            swim: false,
                            climb: true,
                            platform: None,
                            clearance_cost: 0.0,
                        });
                    }
                }
                col.sort_by(|a, b| a.y.partial_cmp(&b.y).unwrap_or(Ordering::Equal));
            }
        }

        // Add swimmable terrain water layers without overwriting solid ground or bridges above.
        for wv in water_voxels {
            let w_occ = f64::from(wv.water_occupancy.clamp(0.0, 1.0));
            let surf_y = (wv.y - 2.0) + 4.0 * w_occ;
            let ix0 = (((wv.x - 2.0 - min_x) / cell_size).floor() as isize)
                .clamp(0, nx as isize - 1) as usize;
            let ix1 = (((wv.x + 2.0 - min_x) / cell_size).floor() as isize)
                .clamp(0, nx as isize - 1) as usize;
            let iz0 = (((wv.z - 2.0 - min_z) / cell_size).floor() as isize)
                .clamp(0, nz as isize - 1) as usize;
            let iz1 = (((wv.z + 2.0 - min_z) / cell_size).floor() as isize)
                .clamp(0, nz as isize - 1) as usize;
            for iz in iz0..=iz1 {
                let row = iz * nx;
                for ix in ix0..=ix1 {
                    let col = &mut columns[row + ix];
                    let has_close_solid = col.iter().any(|l| !l.swim && (l.y - surf_y).abs() < 1.5);
                    let has_close_swim = col.iter().any(|l| l.swim && (l.y - surf_y).abs() < 1.5);
                    if !has_close_solid && !has_close_swim {
                        col.push(NavLayer {
                            y: surf_y,
                            swim: true,
                            climb: false,
                            platform: None,
                            clearance_cost: 0.0,
                        });
                        col.sort_by(|a, b| a.y.partial_cmp(&b.y).unwrap_or(Ordering::Equal));
                    }
                }
            }
        }

        // Optional virtual fallback water plane for games using flat water Parts instead of Terrain.
        if let Some(wl) = opts.water_level {
            for iz in 0..nz {
                let cz = min_z + (iz as f64 + 0.5) * cell_size;
                let row = iz * nx;
                for ix in 0..nx {
                    let cx = min_x + (ix as f64 + 0.5) * cell_size;
                    let col = &mut columns[row + ix];
                    let has_near_layer = col.iter().any(|l| (l.y - wl).abs() < 1.5);
                    if has_near_layer {
                        continue;
                    }
                    let blocked = buckets[row + ix].iter().any(|&oi| {
                        obbs[oi].blocks_capsule(
                            cx,
                            cz,
                            wl,
                            opts.agent_radius,
                            opts.step_height,
                            opts.head_height,
                        )
                    });
                    if !blocked {
                        col.push(NavLayer {
                            y: wl,
                            swim: true,
                            climb: false,
                            platform: None,
                            clearance_cost: 0.0,
                        });
                        col.sort_by(|a, b| a.y.partial_cmp(&b.y).unwrap_or(Ordering::Equal));
                    }
                }
            }
        }

        let mut mesh = Self {
            origin_x: min_x,
            origin_z: min_z,
            cell_size,
            nx,
            nz,
            columns,
            buckets,
            obbs,
            agent_radius: opts.agent_radius,
            step_height: opts.step_height,
            jump_height: opts.jump_height,
            double_jump_height: opts.double_jump_height.max(opts.jump_height),
            allow_double_jump: opts.allow_double_jump,
            head_height: opts.head_height,
            max_drop: opts.max_drop,
        };
        mesh.compute_clearance_costs();
        mesh
    }

    fn compute_clearance_costs(&mut self) {
        const DIRS_8: [(isize, isize); 8] = [
            (1, 0),
            (-1, 0),
            (0, 1),
            (0, -1),
            (1, 1),
            (1, -1),
            (-1, 1),
            (-1, -1),
        ];
        const RING_2: [(isize, isize); 4] = [(2, 0), (-2, 0), (0, 2), (0, -2)];

        let nx_i = self.nx as isize;
        let nz_i = self.nz as isize;
        let mut updates: Vec<(usize, usize, usize, f64)> = Vec::new();
        for iz in 0..self.nz {
            let row = iz * self.nx;
            for ix in 0..self.nx {
                let col_len = self.columns[row + ix].len();
                for li in 0..col_len {
                    let ly = self.columns[row + ix][li].y;
                    let is_climb = self.columns[row + ix][li].climb;
                    let dy_tol = if is_climb { 4.5 } else { self.step_height };
                    let mut hazards = 0usize;
                    for (dx, dz) in DIRS_8 {
                        let nix = ix as isize + dx;
                        let niz = iz as isize + dz;
                        if nix < 0 || niz < 0 || nix >= nx_i || niz >= nz_i {
                            hazards += 1;
                            continue;
                        }
                        let (ux, uz) = (nix as usize, niz as usize);
                        let ncol = &self.columns[uz * self.nx + ux];
                        let has_match = ncol
                            .iter()
                            .any(|l| (l.y - ly).abs() <= dy_tol || (is_climb && l.climb));
                        if !has_match || (!is_climb && self.segment_blocked_at(ix, iz, ux, uz, ly))
                        {
                            hazards += 1;
                        }
                    }
                    let cost = if hazards >= 3 {
                        2.4 * self.cell_size
                    } else if hazards >= 1 {
                        1.4 * self.cell_size
                    } else {
                        let mut ring2_hazard = false;
                        for (dx, dz) in RING_2 {
                            let nix = ix as isize + dx;
                            let niz = iz as isize + dz;
                            if nix < 0 || niz < 0 || nix >= nx_i || niz >= nz_i {
                                ring2_hazard = true;
                                break;
                            }
                            let (ux, uz) = (nix as usize, niz as usize);
                            let ncol = &self.columns[uz * self.nx + ux];
                            if !ncol.iter().any(|l| (l.y - ly).abs() <= dy_tol) {
                                ring2_hazard = true;
                                break;
                            }
                        }
                        if ring2_hazard {
                            0.55 * self.cell_size
                        } else {
                            0.0
                        }
                    };
                    if cost > 0.0 {
                        updates.push((ix, iz, li, cost));
                    }
                }
            }
        }
        for (ix, iz, li, cost) in updates {
            self.columns[iz * self.nx + ix][li].clearance_cost = cost;
        }
    }

    pub fn world_to_cell(&self, x: f64, z: f64) -> (usize, usize) {
        let ix = (((x - self.origin_x) / self.cell_size).floor() as isize)
            .clamp(0, self.nx as isize - 1) as usize;
        let iz = (((z - self.origin_z) / self.cell_size).floor() as isize)
            .clamp(0, self.nz as isize - 1) as usize;
        (ix, iz)
    }

    pub fn cell_center(&self, ix: usize, iz: usize) -> (f64, f64) {
        (
            self.origin_x + (ix as f64 + 0.5) * self.cell_size,
            self.origin_z + (iz as f64 + 0.5) * self.cell_size,
        )
    }

    /// Return True if any column in the NavMesh has multiple stacked walkable layers.
    pub fn has_multi_layer_near(&self, p: Vec3, radius: f64) -> bool {
        let (cx, cz) = self.world_to_cell(p.x, p.z);
        let r = ((radius / self.cell_size).ceil() as isize).max(1);
        let x0 = (cx as isize - r).max(0) as usize;
        let x1 = (cx as isize + r).min(self.nx as isize - 1) as usize;
        let z0 = (cz as isize - r).max(0) as usize;
        let z1 = (cz as isize + r).min(self.nz as isize - 1) as usize;
        for iz in z0..=z1 {
            let row = iz * self.nx;
            for ix in x0..=x1 {
                if self.columns[row + ix].len() >= 2 {
                    return true;
                }
            }
        }
        false
    }

    fn nearest_node(&self, target: Vec3, max_ring: isize) -> Option<(usize, usize, usize)> {
        let (tx, tz) = self.world_to_cell(target.x, target.z);
        let mut best: Option<(f64, usize, usize, usize)> = None;
        for r in 0..=max_ring {
            let mut found_in_ring = false;
            for dz in -r..=r {
                for dx in -r..=r {
                    if r > 0 && dx.abs().max(dz.abs()) != r {
                        continue;
                    }
                    let nx = tx as isize + dx;
                    let nz = tz as isize + dz;
                    if nx < 0 || nz < 0 || nx >= self.nx as isize || nz >= self.nz as isize {
                        continue;
                    }
                    let (ux, uz) = (nx as usize, nz as usize);
                    let col = &self.columns[uz * self.nx + ux];
                    if col.is_empty() {
                        continue;
                    }
                    let (wx, wz) = self.cell_center(ux, uz);
                    for (li, layer) in col.iter().enumerate() {
                        let d_h = (wx - target.x).hypot(wz - target.z);
                        let dy = layer.y - target.y;
                        // Account for HRP-to-floor offset (~3 studs below HRP) while strongly
                        // penalizing roofs/overhangs above target and floors far below.
                        let v_pen = if (-3.8..=0.8).contains(&dy) {
                            if dy <= 0.2 {
                                (-dy) * 0.12
                            } else {
                                dy * 1.5
                            }
                        } else if dy > 0.8 {
                            1.2 + (dy - 0.8) * 4.5
                        } else {
                            0.45 + (-dy - 3.8) * 2.5
                        };
                        let wall_pen = if r > 0 && self.segment_blocked_at(tx, tz, ux, uz, layer.y)
                        {
                            25.0
                        } else {
                            0.0
                        };
                        let score = d_h + v_pen + wall_pen;
                        if best.map(|b| score < b.0).unwrap_or(true) {
                            best = Some((score, ux, uz, li));
                            found_in_ring = true;
                        }
                    }
                }
            }
            if found_in_ring
                && best
                    .map(|b| b.0 < (r as f64 + 1.0) * self.cell_size * 2.0)
                    .unwrap_or(false)
            {
                break;
            }
        }
        best.map(|b| (b.1, b.2, b.3))
    }

    fn cell_blocked_at(&self, ix: usize, iz: usize, foot_y: f64) -> bool {
        let (cx, cz) = self.cell_center(ix, iz);
        self.buckets[iz * self.nx + ix].iter().any(|&oi| {
            self.obbs[oi].blocks_capsule(
                cx,
                cz,
                foot_y,
                self.agent_radius,
                self.step_height,
                self.head_height,
            )
        })
    }

    fn has_jump_headroom(&self, ix: usize, iz: usize, cur_y: f64, target_foot_y: f64) -> bool {
        let (cx, cz) = self.cell_center(ix, iz);
        let jump_head = (target_foot_y - cur_y).max(0.0) + self.head_height;
        !self.buckets[iz * self.nx + ix].iter().any(|&oi| {
            self.obbs[oi].blocks_capsule(
                cx,
                cz,
                cur_y,
                self.agent_radius * 0.85,
                self.step_height,
                jump_head,
            )
        })
    }

    fn segment_blocked_at(&self, ax: usize, az: usize, bx: usize, bz: usize, foot_y: f64) -> bool {
        self.segment_blocked_at_step(ax, az, bx, bz, foot_y, self.step_height)
    }

    fn segment_blocked_at_step(
        &self,
        ax: usize,
        az: usize,
        bx: usize,
        bz: usize,
        foot_y: f64,
        step_h: f64,
    ) -> bool {
        let (x1, z1) = self.cell_center(ax, az);
        let (x2, z2) = self.cell_center(bx, bz);
        let dist = (x2 - x1).hypot(z2 - z1);
        let samples = ((dist / 0.65).ceil() as usize).max(2);
        let bucket_cells: [(usize, usize); 4] = [(ax, az), (bx, bz), (bx, az), (ax, bz)];
        let n_buckets = if ax != bx && az != bz { 4 } else { 2 };
        for s in 1..samples {
            let t = s as f64 / samples as f64;
            let mx = x1 + (x2 - x1) * t;
            let mz = z1 + (z2 - z1) * t;
            for &(cx, cz) in &bucket_cells[..n_buckets] {
                for &oi in &self.buckets[cz * self.nx + cx] {
                    if self.obbs[oi].blocks_capsule(
                        mx,
                        mz,
                        foot_y,
                        self.agent_radius,
                        step_h,
                        self.head_height,
                    ) {
                        return true;
                    }
                }
            }
        }
        false
    }

    #[allow(clippy::too_many_arguments)]
    fn segment_blocked_2cell_step(
        &self,
        ax: usize,
        az: usize,
        mid_x: usize,
        mid_z: usize,
        bx: usize,
        bz: usize,
        foot_y: f64,
        step_h: f64,
    ) -> bool {
        self.segment_blocked_at_step(ax, az, mid_x, mid_z, foot_y, step_h)
            || self.segment_blocked_at_step(mid_x, mid_z, bx, bz, foot_y, step_h)
    }

    fn layer_clearance_at(&self, wx: f64, wy: f64, wz: f64, swim: bool) -> Option<f64> {
        let (ix, iz) = self.world_to_cell(wx, wz);
        let col = &self.columns[iz * self.nx + ix];
        col.iter()
            .find(|l| l.swim == swim && (l.y - wy).abs() <= self.step_height)
            .map(|l| l.clearance_cost)
    }

    fn line_of_sight_3d(&self, a: &Waypoint, b: &Waypoint) -> bool {
        if a.jump
            || b.jump
            || a.double_jump
            || b.double_jump
            || a.climb
            || b.climb
            || a.swim != b.swim
            || a.platform != b.platform
        {
            return false;
        }
        if (b.y - a.y).abs() > self.step_height {
            return false;
        }
        let dist = (b.x - a.x).hypot(b.z - a.z);
        if dist < 1e-4 {
            return true;
        }
        let a_clr = self
            .layer_clearance_at(a.x, a.y, a.z, a.swim)
            .unwrap_or(0.0);
        let b_clr = self
            .layer_clearance_at(b.x, b.y, b.z, b.swim)
            .unwrap_or(0.0);
        let preserve_centerline = a_clr == 0.0 && b_clr == 0.0;
        let edge_thresh = 1.4 * self.cell_size;
        let steps = ((dist / 0.75).ceil() as usize).max(2);
        for s in 1..steps {
            let t = s as f64 / steps as f64;
            let sx = a.x + (b.x - a.x) * t;
            let sy = a.y + (b.y - a.y) * t;
            let sz = a.z + (b.z - a.z) * t;
            let (ix, iz) = self.world_to_cell(sx, sz);
            let col = &self.columns[iz * self.nx + ix];
            let Some(layer) = col
                .iter()
                .find(|l| l.swim == a.swim && (l.y - sy).abs() <= self.step_height)
            else {
                return false;
            };
            if preserve_centerline && layer.clearance_cost >= edge_thresh {
                return false;
            }
            let blocked = self.buckets[iz * self.nx + ix].iter().any(|&oi| {
                self.obbs[oi].blocks_capsule(
                    sx,
                    sz,
                    sy,
                    self.agent_radius * 1.1,
                    self.step_height,
                    self.head_height,
                )
            });
            if blocked {
                return false;
            }
        }
        true
    }

    fn smooth_path(&self, raw: Vec<Waypoint>) -> Vec<Waypoint> {
        if raw.len() <= 2 {
            return raw;
        }
        let mut out = Vec::with_capacity(raw.len());
        let mut i = 0usize;
        out.push(raw[0].clone());
        while i < raw.len() - 1 {
            let mut farthest = i + 1;
            let mut j = raw.len() - 1;
            while j > i + 1 {
                if self.line_of_sight_3d(&raw[i], &raw[j]) {
                    farthest = j;
                    break;
                }
                j -= 1;
            }
            out.push(raw[farthest].clone());
            i = farthest;
        }
        out
    }

    pub fn find_path(&self, start: Vec3, goal: Vec3, smooth: bool) -> Option<Vec<Waypoint>> {
        self.find_path_with_budget(start, goal, smooth, false, 45_000)
            .map(|(wps, _)| wps)
    }

    pub fn find_path_ex(
        &self,
        start: Vec3,
        goal: Vec3,
        smooth: bool,
        allow_partial: bool,
    ) -> Option<Vec<Waypoint>> {
        self.find_path_with_budget(start, goal, smooth, allow_partial, 45_000)
            .map(|(wps, _)| wps)
    }

    /// Find a path returning `(waypoints, is_partial)` with a configurable A* pop budget.
    pub fn find_path_with_budget(
        &self,
        start: Vec3,
        goal: Vec3,
        smooth: bool,
        allow_partial: bool,
        max_pops: usize,
    ) -> Option<(Vec<Waypoint>, bool)> {
        self.find_path_with_options(start, goal, smooth, allow_partial, max_pops, 1.0)
    }

    /// Find a path returning `(waypoints, is_partial)` with configurable pop budget and heuristic weight.
    pub fn find_path_with_options(
        &self,
        start: Vec3,
        goal: Vec3,
        smooth: bool,
        allow_partial: bool,
        max_pops: usize,
        heuristic_weight: f64,
    ) -> Option<(Vec<Waypoint>, bool)> {
        let h_weight = heuristic_weight.max(1.0);
        let start_node = self.nearest_node(start, 8)?;
        let max_x = self.origin_x + self.nx as f64 * self.cell_size;
        let max_z = self.origin_z + self.nz as f64 * self.cell_size;
        let goal_in_bounds = goal.x >= self.origin_x
            && goal.x <= max_x
            && goal.z >= self.origin_z
            && goal.z <= max_z;
        let goal_node = if goal_in_bounds {
            self.nearest_node(goal, 8)
        } else {
            None
        };
        if goal_node.is_none() && !allow_partial {
            return None;
        }

        let (gcx, gcz, gy) = match goal_node {
            Some((gx, gz, gl)) => {
                let (cx, cz) = self.cell_center(gx, gz);
                let y = self.columns[gz * self.nx + gx][gl].y;
                (cx, cz, y)
            }
            None => (goal.x, goal.z, goal.y),
        };

        let heuristic = |ix: usize, iz: usize, li: usize| -> f64 {
            let (wx, wz) = self.cell_center(ix, iz);
            let wy = self.columns[iz * self.nx + ix][li].y;
            let dh = (wx - gcx).hypot(wz - gcz);
            let dv = (wy - gy).abs();
            dh + dv * 1.4
        };

        type NavNode = (usize, usize, usize);
        type CameFrom = HashMap<NavNode, (NavNode, bool, bool, bool)>;

        let reconstruct = |target_node: NavNode, came_from: &CameFrom| -> Vec<Waypoint> {
            let mut rev = Vec::new();
            let mut node = target_node;
            while let Some(&(prev, jumped, double_jumped, climbed)) = came_from.get(&node) {
                let (wx, wz) = self.cell_center(node.0, node.1);
                let layer = &self.columns[node.1 * self.nx + node.0][node.2];
                rev.push(Waypoint {
                    x: wx,
                    y: layer.y,
                    z: wz,
                    jump: jumped,
                    double_jump: double_jumped,
                    climb: climbed,
                    swim: layer.swim,
                    platform: layer.platform.clone(),
                });
                node = prev;
            }
            let (sx, sz) = self.cell_center(start_node.0, start_node.1);
            let sl = &self.columns[start_node.1 * self.nx + start_node.0][start_node.2];
            rev.push(Waypoint {
                x: sx,
                y: sl.y,
                z: sz,
                jump: false,
                double_jump: false,
                climb: sl.climb,
                swim: sl.swim,
                platform: sl.platform.clone(),
            });
            rev.reverse();
            if smooth {
                self.smooth_path(rev)
            } else {
                rev
            }
        };

        let start_h = heuristic(start_node.0, start_node.1, start_node.2);
        let mut best_node = start_node;
        let mut best_h = start_h;

        let effective_max_up = if self.allow_double_jump {
            self.double_jump_height
        } else {
            self.jump_height
        };

        let mut heap: BinaryHeap<(OrdF64, NavNode)> = BinaryHeap::new();
        let mut g_score: HashMap<NavNode, f64> = HashMap::new();
        let mut closed: HashSet<NavNode> = HashSet::new();
        let mut came_from: CameFrom = HashMap::new();

        g_score.insert(start_node, 0.0);
        heap.push((OrdF64(start_h * h_weight), start_node));

        const DIRS_8: [(isize, isize); 8] = [
            (1, 0),
            (-1, 0),
            (0, 1),
            (0, -1),
            (1, 1),
            (1, -1),
            (-1, 1),
            (-1, -1),
        ];
        const JUMP_DIRS_2: [(isize, isize); 8] = [
            (2, 0),
            (-2, 0),
            (0, 2),
            (0, -2),
            (2, 2),
            (2, -2),
            (-2, 2),
            (-2, -2),
        ];
        let mut pops = 0usize;

        while let Some((_, cur)) = heap.pop() {
            if !closed.insert(cur) {
                continue;
            }
            if Some(cur) == goal_node {
                return Some((reconstruct(cur, &came_from), false));
            }
            pops += 1;
            if pops > max_pops {
                break;
            }
            let cur_h = heuristic(cur.0, cur.1, cur.2);
            if cur_h < best_h {
                best_h = cur_h;
                best_node = cur;
            }

            let cur_g = match g_score.get(&cur) {
                Some(&g) => g,
                None => continue,
            };
            let cur_layer = &self.columns[cur.1 * self.nx + cur.0][cur.2];

            // Same-column vertical TrussPart climbing transitions.
            let cur_col = &self.columns[cur.1 * self.nx + cur.0];
            for (nli, nl) in cur_col.iter().enumerate() {
                if nli == cur.2 {
                    continue;
                }
                if !(cur_layer.climb || nl.climb) {
                    continue;
                }
                let dy = (nl.y - cur_layer.y).abs();
                if dy > 4.5 {
                    continue;
                }
                let ng = cur_g + dy * 1.1;
                let next = (cur.0, cur.1, nli);
                if closed.contains(&next) {
                    continue;
                }
                if ng < g_score.get(&next).copied().unwrap_or(f64::INFINITY) {
                    g_score.insert(next, ng);
                    came_from.insert(next, (cur, false, false, true));
                    heap.push((OrdF64(ng + heuristic(cur.0, cur.1, nli) * h_weight), next));
                }
            }

            for (dx, dz) in DIRS_8 {
                let nix = cur.0 as isize + dx;
                let niz = cur.1 as isize + dz;
                if nix < 0 || niz < 0 || nix >= self.nx as isize || niz >= self.nz as isize {
                    continue;
                }
                let (ux, uz) = (nix as usize, niz as usize);
                let n_col = &self.columns[uz * self.nx + ux];
                if n_col.is_empty() {
                    continue;
                }
                let step_dist = (dx as f64).hypot(dz as f64) * self.cell_size;

                for (nli, nl) in n_col.iter().enumerate() {
                    let dy = nl.y - cur_layer.y;
                    // Forbid upward jump-offs sideways from mid-ladder onto non-climb ledges.
                    if cur_layer.climb && !nl.climb && dy > self.step_height {
                        continue;
                    }
                    let is_climb_step = (cur_layer.climb || nl.climb)
                        && dy.abs() <= 4.5
                        && !(cur_layer.climb && !nl.climb && dy > self.step_height);
                    if is_climb_step {
                        let ng = cur_g + step_dist + dy.abs() * 1.1 + nl.clearance_cost;
                        let next = (ux, uz, nli);
                        if closed.contains(&next) {
                            continue;
                        }
                        if ng < g_score.get(&next).copied().unwrap_or(f64::INFINITY) {
                            g_score.insert(next, ng);
                            came_from.insert(next, (cur, false, false, nl.climb));
                            heap.push((OrdF64(ng + heuristic(ux, uz, nli) * h_weight), next));
                        }
                        continue;
                    }
                    if dy > effective_max_up || dy < -self.max_drop {
                        continue;
                    }
                    let foot_hi = cur_layer.y.max(nl.y);
                    let mut double_jumped = self.allow_double_jump && dy > self.jump_height;
                    let mut jumped = !double_jumped && dy > self.step_height;

                    // Check orthogonal corners on diagonal moves so paths never clip wall corners.
                    if dx != 0
                        && dz != 0
                        && !jumped
                        && !double_jumped
                        && (self.cell_blocked_at(ux, cur.1, foot_hi)
                            || self.cell_blocked_at(cur.0, uz, foot_hi))
                    {
                        continue;
                    }

                    // Seal low bridge railings / parapets against dropping off elevated ledges.
                    if dy < -5.0
                        && self.segment_blocked_at_step(cur.0, cur.1, ux, uz, foot_hi, 0.45)
                    {
                        continue;
                    }

                    // Seal thin diagonal fences/railings by checking capsule clearance
                    // along the edge segment. Only allow jumping over a wall/railing when
                    // NOT dropping steeply off an elevated bridge or tower ledge.
                    if self.segment_blocked_at(cur.0, cur.1, ux, uz, foot_hi) {
                        if dy < -4.0 {
                            continue;
                        }
                        let jump_foot = foot_hi + (self.jump_height * 0.65).min(4.8);
                        if !self.segment_blocked_at(cur.0, cur.1, ux, uz, jump_foot) {
                            if !double_jumped {
                                jumped = true;
                            }
                        } else if self.allow_double_jump {
                            let djump_foot = foot_hi + (self.double_jump_height * 0.84).min(10.5);
                            if self.segment_blocked_at(cur.0, cur.1, ux, uz, djump_foot) {
                                continue;
                            }
                            jumped = false;
                            double_jumped = true;
                        } else {
                            continue;
                        }
                    }

                    // Verify overhead takeoff headroom before committing to a jump or double jump.
                    if jumped || double_jumped {
                        let req_foot = if double_jumped {
                            foot_hi
                        } else {
                            cur_layer.y.max(nl.y)
                        };
                        if !self.has_jump_headroom(cur.0, cur.1, cur_layer.y, req_foot) {
                            continue;
                        }
                    }

                    let mut cost = step_dist + dy.abs() * 0.35 + nl.clearance_cost;
                    if dy < -8.0 {
                        // Strongly prefer walking along bridges/ramps over throwing off high ledges.
                        cost += (-dy) * 12.0;
                    } else if dy < -5.0 {
                        cost += (-dy) * 8.0;
                    }
                    if double_jumped {
                        cost += 14.0;
                    } else if jumped {
                        cost += 3.0;
                    }
                    if nl.swim {
                        cost += step_dist * 0.65;
                    }
                    let ng = cur_g + cost;
                    let next = (ux, uz, nli);
                    if closed.contains(&next) {
                        continue;
                    }
                    if ng < g_score.get(&next).copied().unwrap_or(f64::INFINITY) {
                        g_score.insert(next, ng);
                        came_from.insert(next, (cur, jumped, double_jumped, false));
                        heap.push((OrdF64(ng + heuristic(ux, uz, nli) * h_weight), next));
                    }
                }
            }

            // 2-cell cliff jump-up edges across a 1-cell capsule-margin seam next to vertical cliffs.
            for (dx, dz) in JUMP_DIRS_2 {
                let nix = cur.0 as isize + dx;
                let niz = cur.1 as isize + dz;
                if nix < 0 || niz < 0 || nix >= self.nx as isize || niz >= self.nz as isize {
                    continue;
                }
                let mid_x = (cur.0 as isize + dx / 2) as usize;
                let mid_z = (cur.1 as isize + dz / 2) as usize;
                // Only bridge across a missing/blocked intermediate lip cell (not flat walkable ground).
                let mid_has_same_floor = self.columns[mid_z * self.nx + mid_x]
                    .iter()
                    .any(|l| (l.y - cur_layer.y).abs() <= self.step_height);
                if mid_has_same_floor {
                    continue;
                }
                let (ux, uz) = (nix as usize, niz as usize);
                let n_col = &self.columns[uz * self.nx + ux];
                if n_col.is_empty() {
                    continue;
                }
                let step_dist = (dx as f64).hypot(dz as f64) * self.cell_size;
                for (nli, nl) in n_col.iter().enumerate() {
                    let dy = nl.y - cur_layer.y;
                    if dy > self.step_height && dy <= effective_max_up {
                        if cur_layer.climb && !nl.climb {
                            continue;
                        }
                        if !self.has_jump_headroom(cur.0, cur.1, cur_layer.y, nl.y) {
                            continue;
                        }
                        if self.segment_blocked_2cell_step(
                            cur.0,
                            cur.1,
                            mid_x,
                            mid_z,
                            ux,
                            uz,
                            nl.y,
                            self.step_height,
                        ) {
                            continue;
                        }
                        let double_jumped = self.allow_double_jump && dy > self.jump_height;
                        let jumped = !double_jumped;
                        let cost = step_dist
                            + dy * 0.35
                            + nl.clearance_cost
                            + if double_jumped { 14.0 } else { 3.5 };
                        let ng = cur_g + cost;
                        let next = (ux, uz, nli);
                        if closed.contains(&next) {
                            continue;
                        }
                        if ng < g_score.get(&next).copied().unwrap_or(f64::INFINITY) {
                            g_score.insert(next, ng);
                            came_from.insert(next, (cur, jumped, double_jumped, false));
                            heap.push((OrdF64(ng + heuristic(ux, uz, nli) * h_weight), next));
                        }
                    } else if dy < -self.step_height && dy >= -self.max_drop {
                        let mid_has_lower_floor = self.columns[mid_z * self.nx + mid_x]
                            .iter()
                            .any(|l| (l.y - nl.y).abs() <= self.step_height);
                        if mid_has_lower_floor {
                            continue;
                        }
                        if self.segment_blocked_2cell_step(
                            cur.0,
                            cur.1,
                            mid_x,
                            mid_z,
                            ux,
                            uz,
                            cur_layer.y,
                            0.45,
                        ) {
                            continue;
                        }
                        let mut cost = step_dist + (-dy) * 0.35 + nl.clearance_cost + 2.0;
                        if dy < -8.0 {
                            // Same strong preference for ramps/bridges over high ledge drops as DIRS_8.
                            cost += (-dy) * 12.0;
                        } else if dy < -5.0 {
                            cost += (-dy) * 8.0;
                        }
                        if nl.swim {
                            cost += step_dist * 0.65;
                        }
                        let ng = cur_g + cost;
                        let next = (ux, uz, nli);
                        if closed.contains(&next) {
                            continue;
                        }
                        if ng < g_score.get(&next).copied().unwrap_or(f64::INFINITY) {
                            g_score.insert(next, ng);
                            came_from.insert(next, (cur, false, false, false));
                            heap.push((OrdF64(ng + heuristic(ux, uz, nli) * h_weight), next));
                        }
                    }
                }
            }
        }

        if allow_partial && best_node != start_node && (start_h - best_h) >= 4.0 {
            return Some((reconstruct(best_node, &came_from), true));
        }
        None
    }

    pub fn save_debug_png(
        &self,
        path: &Path,
        waypoints: Option<&[Waypoint]>,
        start: Option<Vec3>,
        goal: Option<Vec3>,
        scale: u32,
    ) -> std::io::Result<()> {
        let s = scale.max(1);
        let mut img = RgbImage::new(self.nx as u32 * s, self.nz as u32 * s);
        let mut min_y = f64::INFINITY;
        let mut max_y = f64::NEG_INFINITY;
        for col in &self.columns {
            for l in col {
                min_y = min_y.min(l.y);
                max_y = max_y.max(l.y);
            }
        }
        let span = (max_y - min_y).max(1.0);

        for iz in 0..self.nz {
            for ix in 0..self.nx {
                let col = &self.columns[iz * self.nx + ix];
                let rgb = if col.is_empty() {
                    Rgb([18, 22, 30])
                } else if col.len() >= 2 {
                    // Multi-layer (bridge over water / stacked floor) highlighted cyan-green.
                    Rgb([70, 210, 175])
                } else if col[0].swim {
                    Rgb([30, 95, 195])
                } else {
                    let t = ((col[0].y - min_y) / span).clamp(0.0, 1.0);
                    let v = (55.0 + t * 140.0) as u8;
                    Rgb([v / 2 + 20, v, v + 15])
                };
                for dy in 0..s {
                    for dx in 0..s {
                        img.put_pixel(ix as u32 * s + dx, iz as u32 * s + dy, rgb);
                    }
                }
            }
        }

        let draw_cell = |img: &mut RgbImage, wx: f64, wz: f64, rgb: Rgb<u8>| {
            let (ix, iz) = self.world_to_cell(wx, wz);
            for dy in 0..s {
                for dx in 0..s {
                    img.put_pixel(ix as u32 * s + dx, iz as u32 * s + dy, rgb);
                }
            }
        };

        if let Some(wps) = waypoints {
            for pair in wps.windows(2) {
                let (a, b) = (&pair[0], &pair[1]);
                let d = (b.x - a.x).hypot(b.z - a.z);
                let steps = ((d / (self.cell_size * 0.5)).ceil() as usize).max(1);
                let color = if b.jump {
                    Rgb([255, 140, 40])
                } else {
                    Rgb([255, 220, 60])
                };
                for k in 0..=steps {
                    let t = k as f64 / steps as f64;
                    draw_cell(
                        &mut img,
                        a.x + (b.x - a.x) * t,
                        a.z + (b.z - a.z) * t,
                        color,
                    );
                }
            }
        }
        if let Some(st) = start {
            draw_cell(&mut img, st.x, st.z, Rgb([60, 255, 90]));
        }
        if let Some(gl) = goal {
            draw_cell(&mut img, gl.x, gl.z, Rgb([255, 65, 65]));
        }
        img.save(path).map_err(std::io::Error::other)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ident() -> [f64; 9] {
        [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    }

    #[test]
    fn navmesh3d_routes_from_water_up_ramp_and_across_bridge_to_tower() {
        let mut obbs = Vec::new();
        // Low shoreline bank on the west side (x = -30..-18, y = 2).
        obbs.push(Obb::new(
            Vec3 {
                x: -24.0,
                y: 1.0,
                z: 0.0,
            },
            ident(),
            Vec3 {
                x: 12.0,
                y: 2.0,
                z: 24.0,
            },
            "Part".into(),
            "Bank".into(),
        ));
        // Stepped ramp climbing from y=2 up to y=14 (x = -18..-6).
        for step in 0..6 {
            let h = 2.0 + (step as f64 + 1.0) * 2.0;
            obbs.push(Obb::new(
                Vec3 {
                    x: -17.0 + step as f64 * 2.0,
                    y: h * 0.5,
                    z: 0.0,
                },
                ident(),
                Vec3 {
                    x: 2.2,
                    y: h,
                    z: 6.0,
                },
                "Part".into(),
                format!("Ramp{step}"),
            ));
        }
        // Narrow bridge over water from x=-6..12 at y=14.
        obbs.push(Obb::new(
            Vec3 {
                x: 3.0,
                y: 13.5,
                z: 0.0,
            },
            ident(),
            Vec3 {
                x: 18.0,
                y: 1.0,
                z: 6.0,
            },
            "Part".into(),
            "Bridge".into(),
        ));
        // Elevated tower top at x=12..20, y=14.
        obbs.push(Obb::new(
            Vec3 {
                x: 16.0,
                y: 7.0,
                z: 0.0,
            },
            ident(),
            Vec3 {
                x: 8.0,
                y: 14.0,
                z: 8.0,
            },
            "Part".into(),
            "Tower".into(),
        ));

        // Water lake across x=-20..24 at y=0.
        let mut water_src = Vec::new();
        for ix in -5..=5 {
            for iz in -3..=3 {
                water_src.push(TerrainVoxel {
                    x: ix as f64 * 4.0,
                    y: -1.0,
                    z: iz as f64 * 4.0,
                    material_id: 1,
                    material: "Water".into(),
                    occupancy: 0.0,
                    water_occupancy: 0.8,
                });
            }
        }
        let water_refs: Vec<&TerrainVoxel> = water_src.iter().collect();

        let opts = PlanOptions {
            cell_size: 1.5,
            agent_radius: 1.2,
            ..PlanOptions::default()
        };
        let mesh = VoxelNavMesh3D::build(obbs, &water_refs, (-36.0, -20.0), (28.0, 20.0), &opts);
        let start = Vec3 {
            x: 8.0,
            y: 0.2,
            z: 0.0,
        }; // In water directly under bridge!
        let goal = Vec3 {
            x: 16.0,
            y: 14.0,
            z: 0.0,
        }; // Top of tower!

        assert!(mesh.has_multi_layer_near(start, 4.0));
        let path = mesh
            .find_path(start, goal, true)
            .expect("should find bridge route");
        // In the test, water surface is at y=0.2; Bank is y=2, Ramp climbs y=4..14,
        // Bridge spans x=-6..12 at y=14, Tower is x=12..20 at y=14.
        // Assert that the path starts in water, climbs above y=8, and reaches the tower.
        assert!(
            path.iter().any(|w| w.swim),
            "path should start swimming in water"
        );
        assert!(
            path.iter().any(|w| !w.swim && w.y >= 10.0 && w.x < 0.0),
            "path should climb the west ramp before crossing the bridge, got {:?}",
            path
        );
        let last = path.last().unwrap();
        assert!((last.x - 16.0).abs() < 3.0 && (last.y - 14.0).abs() < 1.5);
    }

    #[test]
    fn navmesh3d_blocks_or_jumps_thin_diagonal_fence() {
        let floor = Obb::new(
            Vec3 {
                x: 0.0,
                y: -0.5,
                z: 0.0,
            },
            ident(),
            Vec3 {
                x: 40.0,
                y: 1.0,
                z: 40.0,
            },
            "Part".into(),
            "Floor".into(),
        );
        // Thin 0.7-stud tall fence (height 10) rotated 45 deg across center.
        let s = std::f64::consts::FRAC_1_SQRT_2;
        let rot45 = [s, 0.0, -s, 0.0, 1.0, 0.0, s, 0.0, s];
        let fence = Obb::new(
            Vec3 {
                x: 0.0,
                y: 5.0,
                z: 0.0,
            },
            rot45,
            Vec3 {
                x: 18.0,
                y: 10.0,
                z: 0.7,
            },
            "Part".into(),
            "ThinFence".into(),
        );

        let opts = PlanOptions {
            cell_size: 1.5,
            agent_radius: 1.2,
            ..PlanOptions::default()
        };
        let mesh =
            VoxelNavMesh3D::build(vec![floor, fence], &[], (-20.0, -20.0), (20.0, 20.0), &opts);
        let start = Vec3 {
            x: -6.0,
            y: 0.0,
            z: -6.0,
        };
        let goal = Vec3 {
            x: 6.0,
            y: 0.0,
            z: 6.0,
        };
        let path = mesh
            .find_path(start, goal, true)
            .expect("should detour around fence");

        // Ensure no consecutive segment passes straight through the fence center.
        for pair in path.windows(2) {
            let (a, b) = (&pair[0], &pair[1]);
            for k in 0..=10 {
                let t = k as f64 / 10.0;
                let mx = a.x + (b.x - a.x) * t;
                let mz = a.z + (b.z - a.z) * t;
                let d_fence = mx.hypot(mz);
                assert!(
                    d_fence > 1.2,
                    "segment leaked through diagonal fence at ({mx:.2}, {mz:.2})"
                );
            }
        }
    }

    #[test]
    fn navmesh3d_uses_double_jump_for_high_ledge() {
        let lower = Obb::new(
            Vec3 {
                x: -10.0,
                y: -0.5,
                z: 0.0,
            },
            ident(),
            Vec3 {
                x: 20.0,
                y: 1.0,
                z: 20.0,
            },
            "Part".into(),
            "Lower".into(),
        );
        // 11-stud high ledge with no ramp (above single jump_height=7.2, within double_jump_height=12.5).
        let upper = Obb::new(
            Vec3 {
                x: 10.0,
                y: 5.5,
                z: 0.0,
            },
            ident(),
            Vec3 {
                x: 20.0,
                y: 11.0,
                z: 20.0,
            },
            "Part".into(),
            "Upper".into(),
        );
        let opts = PlanOptions {
            cell_size: 1.5,
            agent_radius: 1.05,
            allow_double_jump: true,
            ..PlanOptions::default()
        };
        let mesh =
            VoxelNavMesh3D::build(vec![lower, upper], &[], (-20.0, -12.0), (20.0, 12.0), &opts);
        let start = Vec3 {
            x: -4.0,
            y: 0.0,
            z: 0.0,
        };
        let goal = Vec3 {
            x: 6.0,
            y: 11.0,
            z: 0.0,
        };
        let path = mesh
            .find_path(start, goal, true)
            .expect("should find double-jump route");
        assert!(
            path.iter().any(|w| w.double_jump),
            "expected a double_jump waypoint up the 11-stud ledge, got {:?}",
            path
        );
        let last = path.last().unwrap();
        assert!((last.y - 11.0).abs() < 1.0);
    }

    #[test]
    fn navmesh3d_hrp_height_snaps_to_floor_not_overhang_roof() {
        let floor = Obb::new(
            Vec3 {
                x: 6.0,
                y: -0.5,
                z: 0.0,
            },
            ident(),
            Vec3 {
                x: 30.0,
                y: 1.0,
                z: 20.0,
            },
            "Part".into(),
            "Floor".into(),
        );
        // Overhang roof at y = 5.0 (thin slab above walking floor; 5 studs headroom).
        let roof = Obb::new(
            Vec3 {
                x: 6.0,
                y: 5.5,
                z: 0.0,
            },
            ident(),
            Vec3 {
                x: 24.0,
                y: 1.0,
                z: 12.0,
            },
            "Part".into(),
            "Roof".into(),
        );
        let opts = PlanOptions {
            cell_size: 1.5,
            agent_radius: 1.0,
            head_height: 4.5,
            ..PlanOptions::default()
        };
        let mesh =
            VoxelNavMesh3D::build(vec![floor, roof], &[], (-12.0, -12.0), (24.0, 12.0), &opts);
        // HRP positions are ~3 studs above the y=0 floor (closer in raw distance to the y=6 roof top).
        let start = Vec3 {
            x: 0.0,
            y: 3.0,
            z: 0.0,
        };
        let goal = Vec3 {
            x: 12.0,
            y: 3.0,
            z: 0.0,
        };
        let path = mesh
            .find_path(start, goal, true)
            .expect("should find floor path under roof");
        assert!(
            path.iter().all(|w| w.y < 1.0),
            "HRP-height start/goal should snap to y=0 floor, not roof: {:?}",
            path
        );
    }

    #[test]
    fn navmesh3d_prevents_diagonal_corner_cutting() {
        let floor = Obb::new(
            Vec3 {
                x: 0.0,
                y: -0.5,
                z: 0.0,
            },
            ident(),
            Vec3 {
                x: 24.0,
                y: 1.0,
                z: 24.0,
            },
            "Part".into(),
            "Floor".into(),
        );
        // Two walls meeting at (0,0) leaving a tight corner.
        let wall_a = Obb::new(
            Vec3 {
                x: 0.0,
                y: 5.0,
                z: 4.5,
            },
            ident(),
            Vec3 {
                x: 1.5,
                y: 10.0,
                z: 9.0,
            },
            "Part".into(),
            "WallA".into(),
        );
        let wall_b = Obb::new(
            Vec3 {
                x: 4.5,
                y: 5.0,
                z: 0.0,
            },
            ident(),
            Vec3 {
                x: 9.0,
                y: 10.0,
                z: 1.5,
            },
            "Part".into(),
            "WallB".into(),
        );
        let opts = PlanOptions {
            cell_size: 1.5,
            agent_radius: 1.0,
            ..PlanOptions::default()
        };
        let mesh = VoxelNavMesh3D::build(
            vec![floor, wall_a, wall_b],
            &[],
            (-12.0, -12.0),
            (12.0, 12.0),
            &opts,
        );
        let start = Vec3 {
            x: -3.0,
            y: 0.0,
            z: 3.0,
        };
        let goal = Vec3 {
            x: 3.0,
            y: 0.0,
            z: -3.0,
        };
        let path = mesh
            .find_path(start, goal, true)
            .expect("should route around L-corner");
        for pair in path.windows(2) {
            let (a, b) = (&pair[0], &pair[1]);
            for k in 0..=12 {
                let t = k as f64 / 12.0;
                let mx = a.x + (b.x - a.x) * t;
                let mz = a.z + (b.z - a.z) * t;
                assert!(
                    mx.hypot(mz) > 0.9,
                    "path cut across tight L-corner near ({mx:.2}, {mz:.2})"
                );
            }
        }
    }

    #[test]
    fn navmesh3d_blocks_jump_under_low_ceiling() {
        let lower = Obb::new(
            Vec3 {
                x: -6.0,
                y: -0.5,
                z: 0.0,
            },
            ident(),
            Vec3 {
                x: 12.0,
                y: 1.0,
                z: 12.0,
            },
            "Part".into(),
            "Lower".into(),
        );
        // Ledge at y=6 (requires jump).
        let upper = Obb::new(
            Vec3 {
                x: 6.0,
                y: 3.0,
                z: 0.0,
            },
            ident(),
            Vec3 {
                x: 12.0,
                y: 6.0,
                z: 12.0,
            },
            "Part".into(),
            "Upper".into(),
        );
        // Low ceiling at y=7.5 over takeoff side blocks jumping upward into head clearance.
        let ceiling = Obb::new(
            Vec3 {
                x: -6.0,
                y: 8.0,
                z: 0.0,
            },
            ident(),
            Vec3 {
                x: 14.0,
                y: 1.0,
                z: 14.0,
            },
            "Part".into(),
            "Ceiling".into(),
        );
        let opts = PlanOptions {
            cell_size: 1.5,
            agent_radius: 1.0,
            ..PlanOptions::default()
        };
        let mesh = VoxelNavMesh3D::build(
            vec![lower, upper, ceiling],
            &[],
            (-14.0, -8.0),
            (14.0, 8.0),
            &opts,
        );
        let start = Vec3 {
            x: -4.0,
            y: 0.0,
            z: 0.0,
        };
        let goal = Vec3 {
            x: 6.0,
            y: 6.0,
            z: 0.0,
        };
        assert!(
            mesh.find_path(start, goal, true).is_none(),
            "jump should be blocked under low ceiling over takeoff"
        );
    }

    #[test]
    fn navmesh3d_jumps_up_cliff_across_capsule_margin_seam() {
        let lower = Obb::new(
            Vec3 {
                x: -12.0,
                y: -0.5,
                z: 0.0,
            },
            ident(),
            Vec3 {
                x: 24.0,
                y: 1.0,
                z: 20.0,
            },
            "Part".into(),
            "Lower".into(),
        );
        // Vertical cliff wall meeting upper plateau at x=0, height 10 (within double_jump_height=12.5).
        let upper = Obb::new(
            Vec3 {
                x: 10.0,
                y: 5.0,
                z: 0.0,
            },
            ident(),
            Vec3 {
                x: 20.0,
                y: 10.0,
                z: 20.0,
            },
            "Part".into(),
            "Upper".into(),
        );
        let opts = PlanOptions {
            cell_size: 1.5,
            agent_radius: 1.5, // Forces a 1-cell blocked margin right next to the vertical cliff!
            allow_double_jump: true,
            ..PlanOptions::default()
        };
        let mesh =
            VoxelNavMesh3D::build(vec![lower, upper], &[], (-24.0, -12.0), (20.0, 12.0), &opts);
        let start = Vec3 {
            x: -8.0,
            y: 0.0,
            z: 0.0,
        };
        let goal = Vec3 {
            x: 8.0,
            y: 10.0,
            z: 0.0,
        };
        let path = mesh
            .find_path(start, goal, true)
            .expect("should jump across the 1-cell cliff capsule margin seam");
        assert!(
            path.iter().any(|w| w.double_jump),
            "expected double_jump waypoint, got {:?}",
            path
        );
        assert!((path.last().unwrap().y - 10.0).abs() < 1.0);
    }

    #[test]
    fn navmesh3d_descends_cliff_across_capsule_margin_seam() {
        let lower = Obb::new(
            Vec3 {
                x: -12.0,
                y: -0.5,
                z: 0.0,
            },
            ident(),
            Vec3 {
                x: 24.0,
                y: 1.0,
                z: 20.0,
            },
            "Part".into(),
            "Lower".into(),
        );
        let upper = Obb::new(
            Vec3 {
                x: 10.0,
                y: 5.0,
                z: 0.0,
            },
            ident(),
            Vec3 {
                x: 20.0,
                y: 10.0,
                z: 20.0,
            },
            "Part".into(),
            "Upper".into(),
        );
        let opts = PlanOptions {
            cell_size: 1.5,
            agent_radius: 1.5, // Forces a 1-cell blocked dead collar at the foot of the cliff.
            ..PlanOptions::default()
        };
        let mesh = VoxelNavMesh3D::build(
            vec![lower.clone(), upper.clone()],
            &[],
            (-24.0, -12.0),
            (20.0, 12.0),
            &opts,
        );
        let start = Vec3 {
            x: 8.0,
            y: 10.0,
            z: 0.0,
        };
        let goal = Vec3 {
            x: -8.0,
            y: 0.0,
            z: 0.0,
        };
        let path = mesh
            .find_path(start, goal, true)
            .expect("should descend cliff across the 1-cell capsule margin seam");
        assert!(
            path.iter().all(|w| !w.jump),
            "walk-off drop should not require jump: {:?}",
            path
        );
        assert!(path.last().unwrap().y.abs() < 1.0);

        // Adding a low 2.0-stud railing along the cliff lip must block the drop-off.
        let rail = Obb::new(
            Vec3 {
                x: 0.35,
                y: 11.0,
                z: 0.0,
            },
            ident(),
            Vec3 {
                x: 0.7,
                y: 2.0,
                z: 20.0,
            },
            "Part".into(),
            "LipRailing".into(),
        );
        let mesh_railed = VoxelNavMesh3D::build(
            vec![lower, upper, rail],
            &[],
            (-24.0, -12.0),
            (20.0, 12.0),
            &opts,
        );
        assert!(
            mesh_railed.find_path(start, goal, true).is_none(),
            "low railing along cliff lip must block drop-off"
        );
    }

    #[test]
    fn navmesh3d_allow_partial_returns_frontier_path_around_wall() {
        let floor = Obb::new(
            Vec3 {
                x: 0.0,
                y: -0.5,
                z: 0.0,
            },
            ident(),
            Vec3 {
                x: 60.0,
                y: 1.0,
                z: 40.0,
            },
            "Part".into(),
            "Floor".into(),
        );
        // Closed box sealing goal at (15, 0, 0).
        let walls = vec![
            Obb::new(
                Vec3 {
                    x: 10.0,
                    y: 8.0,
                    z: 0.0,
                },
                ident(),
                Vec3 {
                    x: 1.5,
                    y: 16.0,
                    z: 12.0,
                },
                "Part".into(),
                "W1".into(),
            ),
            Obb::new(
                Vec3 {
                    x: 20.0,
                    y: 8.0,
                    z: 0.0,
                },
                ident(),
                Vec3 {
                    x: 1.5,
                    y: 16.0,
                    z: 12.0,
                },
                "Part".into(),
                "W2".into(),
            ),
            Obb::new(
                Vec3 {
                    x: 15.0,
                    y: 8.0,
                    z: 6.0,
                },
                ident(),
                Vec3 {
                    x: 10.0,
                    y: 16.0,
                    z: 1.5,
                },
                "Part".into(),
                "W3".into(),
            ),
            Obb::new(
                Vec3 {
                    x: 15.0,
                    y: 8.0,
                    z: -6.0,
                },
                ident(),
                Vec3 {
                    x: 10.0,
                    y: 16.0,
                    z: 1.5,
                },
                "Part".into(),
                "W4".into(),
            ),
        ];
        let mut obbs = vec![floor];
        obbs.extend(walls);
        let opts = PlanOptions {
            cell_size: 1.5,
            agent_radius: 1.2,
            ..PlanOptions::default()
        };
        let mesh = VoxelNavMesh3D::build(obbs, &[], (-25.0, -20.0), (28.0, 20.0), &opts);
        let start = Vec3 {
            x: -12.0,
            y: 0.0,
            z: 0.0,
        };
        let goal = Vec3 {
            x: 15.0,
            y: 0.0,
            z: 0.0,
        };
        assert!(mesh.find_path_ex(start, goal, true, false).is_none());
        let partial = mesh
            .find_path_ex(start, goal, true, true)
            .expect("allow_partial should return frontier path toward walled-off goal");
        assert!(partial.last().unwrap().x > start.x + 12.0);
    }

    #[test]
    fn navmesh3d_does_not_drop_through_low_bridge_railing() {
        let ground = Obb::new(
            Vec3 {
                x: 0.0,
                y: -0.5,
                z: 0.0,
            },
            ident(),
            Vec3 {
                x: 50.0,
                y: 1.0,
                z: 50.0,
            },
            "Part".into(),
            "Ground".into(),
        );
        // Elevated bridge running along +X (x = -12..12, z = -4..4, top y = 14).
        let bridge = Obb::new(
            Vec3 {
                x: 0.0,
                y: 13.5,
                z: 0.0,
            },
            ident(),
            Vec3 {
                x: 24.0,
                y: 1.0,
                z: 8.0,
            },
            "Part".into(),
            "Bridge".into(),
        );
        // Low 2.0-stud side railing along z = +4 (below step_height=2.2, above 0.8).
        let rail = Obb::new(
            Vec3 {
                x: 0.0,
                y: 15.0,
                z: 4.0,
            },
            ident(),
            Vec3 {
                x: 24.0,
                y: 2.0,
                z: 0.7,
            },
            "Part".into(),
            "LowRailing".into(),
        );
        // Stepped ramp down from the east end of the bridge (x=12..24) to ground.
        let mut obbs = vec![ground, bridge, rail];
        for i in 0..7 {
            let h = 14.0 - (i as f64 + 1.0) * 2.0;
            if h > 0.0 {
                obbs.push(Obb::new(
                    Vec3 {
                        x: 13.0 + i as f64 * 2.0,
                        y: h * 0.5,
                        z: 0.0,
                    },
                    ident(),
                    Vec3 {
                        x: 2.2,
                        y: h,
                        z: 6.0,
                    },
                    "Part".into(),
                    format!("RampDown{i}"),
                ));
            }
        }
        let opts = PlanOptions {
            cell_size: 1.5,
            agent_radius: 1.0,
            ..PlanOptions::default()
        };
        let mesh = VoxelNavMesh3D::build(obbs, &[], (-20.0, -16.0), (30.0, 20.0), &opts);
        let start = Vec3 {
            x: -8.0,
            y: 14.0,
            z: 0.0,
        };
        let goal = Vec3 {
            x: -8.0,
            y: 0.0,
            z: 12.0,
        };
        let path = mesh
            .find_path(start, goal, true)
            .expect("should stay on bridge to ramp instead of dropping over railing");
        // Every drop from bridge deck (y>=10) must happen at the east ramp (x>=10), not over the railing.
        assert!(
            !path
                .windows(2)
                .any(|w| w[0].y >= 10.0 && w[1].y < 10.0 && w[0].x < 10.0),
            "path dropped over the low side railing: {:?}",
            path
        );
        assert!(
            path.iter().any(|w| w.x >= 10.0 && w.y >= 12.0),
            "expected path to continue across bridge to the east ramp: {:?}",
            path
        );
    }

    #[test]
    fn navmesh3d_prefers_center_of_narrow_bridge_via_clearance_cost() {
        let bridge = Obb::new(
            Vec3 {
                x: 0.0,
                y: 9.5,
                z: 0.0,
            },
            ident(),
            Vec3 {
                x: 40.0,
                y: 1.0,
                z: 12.0,
            },
            "Part".into(),
            "WideBridge".into(),
        );
        let opts = PlanOptions {
            cell_size: 1.5,
            agent_radius: 1.0,
            ..PlanOptions::default()
        };
        let mesh = VoxelNavMesh3D::build(vec![bridge], &[], (-24.0, -12.0), (24.0, 12.0), &opts);
        let start = Vec3 {
            x: -16.0,
            y: 10.0,
            z: 0.0,
        };
        let goal = Vec3 {
            x: 16.0,
            y: 10.0,
            z: 0.0,
        };
        let path = mesh
            .find_path(start, goal, true)
            .expect("should cross bridge");
        assert!(
            path.iter().all(|w| w.z.abs() <= 2.5),
            "expected bridge path to stay centered, got {:?}",
            path
        );
    }

    #[test]
    fn navmesh3d_routes_across_virtual_water_level() {
        let shore_a = Obb::new(
            Vec3 {
                x: -16.0,
                y: 0.0,
                z: 0.0,
            },
            ident(),
            Vec3 {
                x: 12.0,
                y: 2.0,
                z: 16.0,
            },
            "Part".into(),
            "ShoreA".into(),
        );
        let shore_b = Obb::new(
            Vec3 {
                x: 16.0,
                y: 0.0,
                z: 0.0,
            },
            ident(),
            Vec3 {
                x: 12.0,
                y: 2.0,
                z: 16.0,
            },
            "Part".into(),
            "ShoreB".into(),
        );
        let opts = PlanOptions {
            cell_size: 1.5,
            agent_radius: 1.0,
            water_level: Some(0.0),
            ..PlanOptions::default()
        };
        let mesh = VoxelNavMesh3D::build(
            vec![shore_a, shore_b],
            &[],
            (-25.0, -12.0),
            (25.0, 12.0),
            &opts,
        );
        let path = mesh
            .find_path(
                Vec3 {
                    x: -16.0,
                    y: 1.0,
                    z: 0.0,
                },
                Vec3 {
                    x: 16.0,
                    y: 1.0,
                    z: 0.0,
                },
                true,
            )
            .expect("should swim across virtual water_level");
        assert!(
            path.iter().any(|w| w.swim),
            "expected swim waypoints, got {:?}",
            path
        );
    }

    #[test]
    fn navmesh3d_climbs_truss_ladder() {
        let lower = Obb::new(
            Vec3 {
                x: -6.0,
                y: -0.5,
                z: 0.0,
            },
            ident(),
            Vec3 {
                x: 12.0,
                y: 1.0,
                z: 12.0,
            },
            "Part".into(),
            "Lower".into(),
        );
        let upper = Obb::new(
            Vec3 {
                x: 6.0,
                y: 15.5,
                z: 0.0,
            },
            ident(),
            Vec3 {
                x: 12.0,
                y: 1.0,
                z: 12.0,
            },
            "Part".into(),
            "Upper".into(),
        );
        let ladder = Obb::new(
            Vec3 {
                x: -0.5,
                y: 8.0,
                z: 0.0,
            },
            ident(),
            Vec3 {
                x: 2.0,
                y: 16.0,
                z: 2.0,
            },
            "TrussPart".into(),
            "Ladder".into(),
        );
        let opts = PlanOptions {
            cell_size: 1.5,
            agent_radius: 1.0,
            allow_double_jump: false,
            ..PlanOptions::default()
        };
        let mesh = VoxelNavMesh3D::build(
            vec![lower, upper, ladder],
            &[],
            (-14.0, -10.0),
            (14.0, 10.0),
            &opts,
        );
        let path = mesh
            .find_path(
                Vec3 {
                    x: -6.0,
                    y: 0.0,
                    z: 0.0,
                },
                Vec3 {
                    x: 6.0,
                    y: 16.0,
                    z: 0.0,
                },
                true,
            )
            .expect("should climb TrussPart ladder to upper platform");
        assert!(
            path.iter().any(|w| w.climb),
            "expected climb waypoints, got {:?}",
            path
        );
        for w in path.iter().filter(|w| w.climb) {
            let hdist = (w.x - (-0.5)).hypot(w.z - 0.0);
            assert!(
                hdist <= 1.5,
                "climb waypoint too far from truss center: {:?}",
                w
            );
        }
        let max_climb_y = path
            .iter()
            .filter(|w| w.climb)
            .map(|w| w.y)
            .fold(f64::NEG_INFINITY, f64::max);
        assert!(
            max_climb_y >= 14.5,
            "expected climb to reach near top of truss, max_climb_y={max_climb_y}"
        );
        assert!((path.last().unwrap().y - 16.0).abs() < 1.5);
    }

    #[test]
    fn navmesh3d_respects_allow_double_jump_false() {
        let lower = Obb::new(
            Vec3 {
                x: -10.0,
                y: -0.5,
                z: 0.0,
            },
            ident(),
            Vec3 {
                x: 20.0,
                y: 1.0,
                z: 20.0,
            },
            "Part".into(),
            "Lower".into(),
        );
        let upper = Obb::new(
            Vec3 {
                x: 10.0,
                y: 5.5,
                z: 0.0,
            },
            ident(),
            Vec3 {
                x: 20.0,
                y: 11.0,
                z: 20.0,
            },
            "Part".into(),
            "Upper".into(),
        );
        let opts = PlanOptions {
            cell_size: 1.5,
            agent_radius: 1.05,
            allow_double_jump: false,
            ..PlanOptions::default()
        };
        let mesh =
            VoxelNavMesh3D::build(vec![lower, upper], &[], (-20.0, -12.0), (20.0, 12.0), &opts);
        assert!(
            mesh.find_path(
                Vec3 {
                    x: -4.0,
                    y: 0.0,
                    z: 0.0
                },
                Vec3 {
                    x: 6.0,
                    y: 11.0,
                    z: 0.0
                },
                true
            )
            .is_none(),
            "11-stud ledge must be unreachable when allow_double_jump is false"
        );
    }

    #[test]
    fn navmesh3d_sliding_window_routes_toward_distant_goal_outside_box() {
        let floor = Obb::new(
            Vec3 {
                x: 0.0,
                y: -0.5,
                z: 0.0,
            },
            ident(),
            Vec3 {
                x: 200.0,
                y: 1.0,
                z: 40.0,
            },
            "Part".into(),
            "LongFloor".into(),
        );
        let opts = PlanOptions {
            cell_size: 2.0,
            agent_radius: 1.0,
            ..PlanOptions::default()
        };
        // Window covers only x in [-30, 30], while goal is at x = 180 (far outside box!).
        let mesh = VoxelNavMesh3D::build(vec![floor], &[], (-30.0, -20.0), (30.0, 20.0), &opts);
        let path = mesh
            .find_path_ex(
                Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                },
                Vec3 {
                    x: 180.0,
                    y: 0.0,
                    z: 0.0,
                },
                true,
                true,
            )
            .expect("should route to window frontier toward distant goal");
        assert!(
            path.last().unwrap().x >= 24.0,
            "expected frontier near x=30, got {:?}",
            path
        );
    }

    #[test]
    fn navmesh3d_climbs_part_rung_ladder() {
        let lower = Obb::new(
            Vec3 {
                x: -8.0,
                y: -0.5,
                z: 0.0,
            },
            ident(),
            Vec3 {
                x: 16.0,
                y: 1.0,
                z: 16.0,
            },
            "Part".into(),
            "Lower".into(),
        );
        let upper = Obb::new(
            Vec3 {
                x: 8.0,
                y: 21.5,
                z: 0.0,
            },
            ident(),
            Vec3 {
                x: 16.0,
                y: 1.0,
                z: 16.0,
            },
            "Part".into(),
            "Upper".into(),
        );
        let mut obbs = vec![lower, upper];
        // 14 thin rungs rotated 30 deg around Y, spaced 1.5 studs from y=1.0 to y=20.5.
        let angle = 30.0_f64.to_radians();
        let (s, c) = angle.sin_cos();
        let rot30 = [c, 0.0, s, 0.0, 1.0, 0.0, -s, 0.0, c];
        for i in 0..14 {
            obbs.push(Obb::new(
                Vec3 {
                    x: -0.5,
                    y: 1.0 + i as f64 * 1.5,
                    z: 0.0,
                },
                rot30,
                Vec3 {
                    x: 0.7,
                    y: 0.6,
                    z: 5.0,
                },
                "Part".into(),
                format!("LadderRung{i}"),
            ));
        }
        let opts = PlanOptions {
            cell_size: 1.5,
            agent_radius: 1.0,
            allow_double_jump: false,
            ..PlanOptions::default()
        };
        let mesh = VoxelNavMesh3D::build(obbs, &[], (-16.0, -12.0), (16.0, 12.0), &opts);
        let (path, partial) = mesh
            .find_path_with_budget(
                Vec3 {
                    x: -4.0,
                    y: 0.0,
                    z: 0.0,
                },
                Vec3 {
                    x: 6.0,
                    y: 22.0,
                    z: 0.0,
                },
                true,
                false,
                45_000,
            )
            .expect("should climb rotated Part-rung ladder to upper deck");
        assert!(!partial, "expected exact path via Part-rung ladder");
        assert!(
            path.iter().any(|w| w.climb),
            "expected climb waypoints, got {:?}",
            path
        );
        assert!((path.last().unwrap().y - 22.0).abs() < 1.5);
    }

    #[test]
    fn navmesh3d_reports_partial_flag() {
        let floor = Obb::new(
            Vec3 {
                x: 0.0,
                y: -0.5,
                z: 0.0,
            },
            ident(),
            Vec3 {
                x: 60.0,
                y: 1.0,
                z: 40.0,
            },
            "Part".into(),
            "Floor".into(),
        );
        let opts = PlanOptions {
            cell_size: 1.5,
            agent_radius: 1.0,
            ..PlanOptions::default()
        };
        let open_mesh = VoxelNavMesh3D::build(
            vec![floor.clone()],
            &[],
            (-25.0, -20.0),
            (28.0, 20.0),
            &opts,
        );
        let (_, exact_partial) = open_mesh
            .find_path_with_budget(
                Vec3 {
                    x: -10.0,
                    y: 0.0,
                    z: 0.0,
                },
                Vec3 {
                    x: 10.0,
                    y: 0.0,
                    z: 0.0,
                },
                true,
                true,
                45_000,
            )
            .expect("open floor should return exact path");
        assert!(!exact_partial, "exact path must report partial=false");

        let walls = vec![
            Obb::new(
                Vec3 {
                    x: 10.0,
                    y: 8.0,
                    z: 0.0,
                },
                ident(),
                Vec3 {
                    x: 1.5,
                    y: 16.0,
                    z: 12.0,
                },
                "Part".into(),
                "W1".into(),
            ),
            Obb::new(
                Vec3 {
                    x: 20.0,
                    y: 8.0,
                    z: 0.0,
                },
                ident(),
                Vec3 {
                    x: 1.5,
                    y: 16.0,
                    z: 12.0,
                },
                "Part".into(),
                "W2".into(),
            ),
            Obb::new(
                Vec3 {
                    x: 15.0,
                    y: 8.0,
                    z: 6.0,
                },
                ident(),
                Vec3 {
                    x: 10.0,
                    y: 16.0,
                    z: 1.5,
                },
                "Part".into(),
                "W3".into(),
            ),
            Obb::new(
                Vec3 {
                    x: 15.0,
                    y: 8.0,
                    z: -6.0,
                },
                ident(),
                Vec3 {
                    x: 10.0,
                    y: 16.0,
                    z: 1.5,
                },
                "Part".into(),
                "W4".into(),
            ),
        ];
        let mut obbs = vec![floor];
        obbs.extend(walls);
        let walled_mesh = VoxelNavMesh3D::build(obbs, &[], (-25.0, -20.0), (28.0, 20.0), &opts);
        let (_, walled_partial) = walled_mesh
            .find_path_with_budget(
                Vec3 {
                    x: -12.0,
                    y: 0.0,
                    z: 0.0,
                },
                Vec3 {
                    x: 15.0,
                    y: 0.0,
                    z: 0.0,
                },
                true,
                true,
                45_000,
            )
            .expect("walled goal with allow_partial should return partial frontier");
        assert!(
            walled_partial,
            "partial frontier path must report partial=true"
        );
    }
}
