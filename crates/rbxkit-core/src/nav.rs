//! Pure safe-Rust 3-tier navigation planner.
//!
//! Moves world geometry rasterization (`Obb`, convex hull expansion,
//! `CollisionGroup` filtering, `Terrain` solid/water voxels, `TrussPart`
//! climbing) and A* pathfinding (`GridMap25D`, `SurfaceGraph3D`) into
//! `rbxkit-core` so planning runs in a few milliseconds without serializing
//! thousands of parts/voxels over JSON. Python (`python/nav.py`) stays the
//! customizable steering and high-level navigation layer on top.

use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashMap, HashSet};
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::{Duration, Instant};

use image::{Rgb, RgbImage};
use serde::{Deserialize, Serialize};

use crate::datamodel;
use crate::error::{Error, Result};
use crate::memory::MemReader;
use crate::offsets::Offsets;
use crate::project::Vec3;
use crate::props::{self, GetResult};
use crate::world::{
    self, CollisionGroupTable, MotionTracker, PartSnapshot, PartsQuery, TerrainQuery, TerrainVoxel,
};

const MOVING_SPEED_THRESHOLD: f64 = 0.5;
const MAX_SWEEP_DIST: f64 = 12.0;

/// Ordered `f64` wrapper for `BinaryHeap` (NaN sorts last).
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

/// World-space navigation waypoint emitted by the planner.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct Waypoint {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    #[serde(default)]
    pub jump: bool,
    #[serde(default)]
    pub double_jump: bool,
    #[serde(default)]
    pub climb: bool,
    #[serde(default)]
    pub swim: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub platform: Option<String>,
}

impl Waypoint {
    fn new(x: f64, y: f64, z: f64) -> Self {
        Self {
            x,
            y,
            z,
            jump: false,
            double_jump: false,
            climb: false,
            swim: false,
            platform: None,
        }
    }
}

/// Planner tier selection.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum NavMode {
    Auto,
    Direct,
    Grid25D,
    Surface3D,
    NavMesh3D,
}

impl NavMode {
    pub fn parse_str(s: &str) -> Result<Self> {
        match s.trim().to_ascii_lowercase().as_str() {
            "auto" => Ok(NavMode::Auto),
            "direct" => Ok(NavMode::Direct),
            "grid25d" | "grid" | "25d" => Ok(NavMode::Grid25D),
            "surface3d" | "surface" | "3d" => Ok(NavMode::Surface3D),
            "navmesh3d" | "navmesh" | "voxel3d" => Ok(NavMode::NavMesh3D),
            other => Err(Error::BadArguments {
                message: format!(
                    "unknown nav mode '{other}' (expected auto, direct, grid25d, surface3d, or navmesh3d)"
                ),
            }),
        }
    }

    pub fn as_str(self) -> &'static str {
        match self {
            NavMode::Auto => "auto",
            NavMode::Direct => "direct",
            NavMode::Grid25D => "grid25d",
            NavMode::Surface3D => "surface3d",
            NavMode::NavMesh3D => "navmesh3d",
        }
    }
}

/// Tuning parameters for [`plan_from_world`] and [`plan_live`].
#[derive(Debug, Clone)]
pub struct PlanOptions {
    pub mode: NavMode,
    pub cell_size: f64,
    pub agent_radius: f64,
    pub step_height: f64,
    pub jump_height: f64,
    pub double_jump_height: f64,
    pub jump_gap: f64,
    pub max_drop: f64,
    pub head_height: f64,
    pub bounds_pad: f64,
    pub predict_horizon_s: f64,
    pub allow_partial: bool,
    pub allow_double_jump: bool,
    pub water_level: Option<f64>,
    pub max_window: Option<f64>,
    pub blocked_points: Vec<Vec3>,
    pub debug_png: Option<PathBuf>,
}

impl Default for PlanOptions {
    fn default() -> Self {
        Self {
            mode: NavMode::Auto,
            cell_size: 2.0,
            agent_radius: 1.5,
            step_height: 2.2,
            jump_height: 6.2,
            double_jump_height: 12.5,
            jump_gap: 10.0,
            max_drop: 25.0,
            head_height: 5.0,
            bounds_pad: 24.0,
            predict_horizon_s: 0.75,
            allow_partial: false,
            allow_double_jump: false,
            water_level: None,
            max_window: None,
            blocked_points: Vec::new(),
            debug_png: None,
        }
    }
}

/// Result returned by [`plan_from_world`] and [`plan_live`].
#[derive(Debug, Clone, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct PlanResult {
    pub found: bool,
    #[serde(default)]
    pub partial: bool,
    pub mode: String,
    pub start: Vec3,
    pub goal: Vec3,
    pub waypoints: Vec<Waypoint>,
    pub duration_ms: f64,
    pub parts_count: usize,
    pub voxels_count: usize,
    pub moving_parts_count: usize,
}

/// Request parameters for [`plan_live`].
#[derive(Debug, Clone)]
pub struct LivePlanRequest {
    pub start: Option<Vec3>,
    pub goal: Option<Vec3>,
    pub target: Option<String>,
    pub player_name: Option<String>,
    pub radius: f64,
    pub exclude: Option<Vec<String>>,
    pub collider_group: Option<u8>,
    pub include_terrain: bool,
    pub include_hulls: bool,
    pub dynamic_window_ms: u64,
    pub options: PlanOptions,
}

impl Default for LivePlanRequest {
    fn default() -> Self {
        Self {
            start: None,
            goal: None,
            target: None,
            player_name: None,
            radius: 160.0,
            exclude: None,
            collider_group: None,
            include_terrain: true,
            include_hulls: true,
            dynamic_window_ms: 0,
            options: PlanOptions::default(),
        }
    }
}

/// Returns whether a [`PartSnapshot`] should be treated as solid against `collider_group`.
pub fn is_part_solid(
    part: &PartSnapshot,
    collider_group: Option<u8>,
    cg_table: Option<&CollisionGroupTable>,
) -> bool {
    let solid = part.can_collide.unwrap_or(part.transparency < 0.99);
    if !solid {
        return false;
    }
    if let (Some(cg), Some(tbl)) = (collider_group, cg_table) {
        let part_cg = part.collision_group_id.unwrap_or(0);
        if !tbl.collides(cg, part_cg) {
            return false;
        }
    }
    true
}

/// Oriented bounding box representing a `BasePart`, `WedgePart`, `TrussPart`,
/// hull box, or terrain voxel.
#[derive(Debug, Clone)]
pub struct Obb {
    pub path: String,
    pub class_name: String,
    pub cx: f64,
    pub cy: f64,
    pub cz: f64,
    /// Row-major 3×3 rotation matrix.
    pub rot: [f64; 9],
    pub hx: f64,
    pub hy: f64,
    pub hz: f64,
    pub aabb_min_x: f64,
    pub aabb_min_y: f64,
    pub aabb_min_z: f64,
    pub aabb_max_x: f64,
    pub aabb_max_y: f64,
    pub aabb_max_z: f64,
    pub velocity: Option<Vec3>,
    pub is_swept_ghost: bool,
    /// Optional outward half-space planes `[nx, ny, nz, d]` in OBB-local space
    /// (`nx*lx + ny*ly + nz*lz <= d` is inside the convex polyhedron).
    pub planes: Option<Arc<[[f64; 4]]>>,
}

impl Obb {
    pub fn new(center: Vec3, rot: [f64; 9], size: Vec3, class_name: String, path: String) -> Self {
        let hx = (size.x * 0.5).max(0.0);
        let hy = (size.y * 0.5).max(0.0);
        let hz = (size.z * 0.5).max(0.0);
        let ax = rot[0].abs() * hx + rot[1].abs() * hy + rot[2].abs() * hz;
        let ay = rot[3].abs() * hx + rot[4].abs() * hy + rot[5].abs() * hz;
        let az = rot[6].abs() * hx + rot[7].abs() * hy + rot[8].abs() * hz;
        Self {
            path,
            class_name,
            cx: center.x,
            cy: center.y,
            cz: center.z,
            rot,
            hx,
            hy,
            hz,
            aabb_min_x: center.x - ax,
            aabb_max_x: center.x + ax,
            aabb_min_y: center.y - ay,
            aabb_max_y: center.y + ay,
            aabb_min_z: center.z - az,
            aabb_max_z: center.z + az,
            velocity: None,
            is_swept_ghost: false,
            planes: None,
        }
    }

    pub fn from_part(part: &PartSnapshot) -> Self {
        Self::new(
            part.position,
            part.rotation,
            part.size,
            part.class.clone(),
            part.path.clone(),
        )
    }

    /// Expand a `PartSnapshot` into its world-space convex hull `Obb`s, falling
    /// back to a single full-part `Obb` when `collision_hulls` is absent/empty.
    pub fn from_part_hulls(part: &PartSnapshot) -> Vec<Self> {
        let Some(ref hulls) = part.collision_hulls else {
            return vec![Self::from_part(part)];
        };
        if hulls.is_empty() {
            return vec![Self::from_part(part)];
        }
        let r = part.rotation;
        let mut out = Vec::with_capacity(hulls.len());
        for (idx, hull) in hulls.iter().enumerate() {
            let sx = (hull.max.x - hull.min.x).max(0.0);
            let sy = (hull.max.y - hull.min.y).max(0.0);
            let sz = (hull.max.z - hull.min.z).max(0.0);
            if sx <= 0.0 || sy <= 0.0 || sz <= 0.0 {
                continue;
            }
            let lcx = 0.5 * (hull.min.x + hull.max.x);
            let lcy = 0.5 * (hull.min.y + hull.max.y);
            let lcz = 0.5 * (hull.min.z + hull.max.z);
            let center = Vec3 {
                x: part.position.x + r[0] * lcx + r[1] * lcy + r[2] * lcz,
                y: part.position.y + r[3] * lcx + r[4] * lcy + r[5] * lcz,
                z: part.position.z + r[6] * lcx + r[7] * lcy + r[8] * lcz,
            };
            let mut obb = Self::new(
                center,
                r,
                Vec3 {
                    x: sx,
                    y: sy,
                    z: sz,
                },
                "Part".into(),
                format!("{}#hull{idx}", part.path),
            );
            if let Some(ref part_planes) = hull.planes {
                if !part_planes.is_empty() {
                    let shifted: Vec<[f64; 4]> = part_planes
                        .iter()
                        .map(|&[nx, ny, nz, d]| [nx, ny, nz, d - (nx * lcx + ny * lcy + nz * lcz)])
                        .collect();
                    obb.planes = Some(Arc::from(shifted));
                }
            }
            out.push(obb);
        }
        if out.is_empty() {
            vec![Self::from_part(part)]
        } else {
            out
        }
    }

    pub fn world_to_local(&self, x: f64, y: f64, z: f64) -> (f64, f64, f64) {
        let dx = x - self.cx;
        let dy = y - self.cy;
        let dz = z - self.cz;
        let r = &self.rot;
        (
            r[0] * dx + r[3] * dy + r[6] * dz,
            r[1] * dx + r[4] * dy + r[7] * dz,
            r[2] * dx + r[5] * dy + r[8] * dz,
        )
    }

    pub fn local_to_world(&self, lx: f64, ly: f64, lz: f64) -> (f64, f64, f64) {
        let r = &self.rot;
        (
            self.cx + r[0] * lx + r[1] * ly + r[2] * lz,
            self.cy + r[3] * lx + r[4] * ly + r[5] * lz,
            self.cz + r[6] * lx + r[7] * ly + r[8] * lz,
        )
    }

    /// Return the highest world Y on this OBB at `(x, z)`, or `None` if missed.
    pub fn top_y_at(&self, x: f64, z: f64) -> Option<f64> {
        let eps = 1e-5;
        if x < self.aabb_min_x - eps
            || x > self.aabb_max_x + eps
            || z < self.aabb_min_z - eps
            || z > self.aabb_max_z + eps
        {
            return None;
        }

        let m22 = self.rot[4];
        if m22.abs() > 0.999 && self.planes.is_none() {
            let (lx, _, lz) = self.world_to_local(x, self.cy, z);
            if lx.abs() > self.hx + eps || lz.abs() > self.hz + eps {
                return None;
            }
            if self.class_name == "WedgePart" && m22 > 0.0 && self.hz > 1e-6 {
                let slope_y = self.hy * (lz / self.hz).clamp(-1.0, 1.0);
                return Some(self.cy + slope_y);
            }
            return Some(self.cy + self.hy);
        }

        // General rotated OBB vertical ray intersection.
        let (l0x, l0y, l0z) = self.world_to_local(x, self.cy, z);
        let dx = self.rot[3];
        let dy = self.rot[4];
        let dz = self.rot[5];
        let mut t_min = f64::NEG_INFINITY;
        let mut t_max = f64::INFINITY;
        for (l0, d, h) in [(l0x, dx, self.hx), (l0y, dy, self.hy), (l0z, dz, self.hz)] {
            if d.abs() < 1e-9 {
                if l0.abs() > h + eps {
                    return None;
                }
            } else {
                let mut t1 = (-h - l0) / d;
                let mut t2 = (h - l0) / d;
                if t1 > t2 {
                    std::mem::swap(&mut t1, &mut t2);
                }
                t_min = t_min.max(t1);
                t_max = t_max.min(t2);
                if t_min > t_max {
                    return None;
                }
            }
        }

        if self.class_name == "WedgePart" {
            let c0 = self.hz * l0y - self.hy * l0z;
            let cd = self.hz * dy - self.hy * dz;
            if cd.abs() < 1e-9 {
                if c0 > eps * (self.hz + self.hy) {
                    return None;
                }
            } else {
                let t_plane = -c0 / cd;
                if cd > 0.0 {
                    t_max = t_max.min(t_plane);
                } else {
                    t_min = t_min.max(t_plane);
                }
                if t_min > t_max {
                    return None;
                }
            }
        }

        if let Some(ref planes) = self.planes {
            for &[nx, ny, nz, d] in planes.iter() {
                let c0 = nx * l0x + ny * l0y + nz * l0z - d;
                let cd = nx * dx + ny * dy + nz * dz;
                if cd.abs() < 1e-9 {
                    if c0 > eps {
                        return None;
                    }
                } else {
                    let t_plane = -c0 / cd;
                    if cd > 0.0 {
                        t_max = t_max.min(t_plane);
                    } else {
                        t_min = t_min.max(t_plane);
                    }
                    if t_min > t_max + eps {
                        return None;
                    }
                }
            }
        }

        Some(self.cy + t_max)
    }

    pub fn sphere_intersects(&self, x: f64, y: f64, z: f64, radius: f64) -> bool {
        if x + radius < self.aabb_min_x
            || x - radius > self.aabb_max_x
            || y + radius < self.aabb_min_y
            || y - radius > self.aabb_max_y
            || z + radius < self.aabb_min_z
            || z - radius > self.aabb_max_z
        {
            return false;
        }
        let (lx, ly, lz) = self.world_to_local(x, y, z);
        let qx = lx.clamp(-self.hx, self.hx);
        let qy = ly.clamp(-self.hy, self.hy);
        let qz = lz.clamp(-self.hz, self.hz);
        let dx = lx - qx;
        let dy = ly - qy;
        let dz = lz - qz;
        if dx * dx + dy * dy + dz * dz > radius * radius {
            return false;
        }
        if self.class_name == "WedgePart" && self.hz > 1e-6 && self.hy > 1e-6 {
            let nlen = self.hz.hypot(self.hy);
            let signed = (self.hz * ly - self.hy * lz) / nlen;
            if signed > radius {
                return false;
            }
        }
        if let Some(ref planes) = self.planes {
            for &[nx, ny, nz, d] in planes.iter() {
                if nx * lx + ny * ly + nz * lz - d > radius {
                    return false;
                }
            }
        }
        true
    }

    pub fn blocks_capsule(
        &self,
        x: f64,
        z: f64,
        foot_y: f64,
        radius: f64,
        step_height: f64,
        head_height: f64,
    ) -> bool {
        let y_lo = foot_y + step_height;
        let y_hi = foot_y + head_height;
        if x + radius < self.aabb_min_x
            || x - radius > self.aabb_max_x
            || z + radius < self.aabb_min_z
            || z - radius > self.aabb_max_z
            || y_hi < self.aabb_min_y
            || y_lo > self.aabb_max_y
        {
            return false;
        }
        let r = radius.max(0.05);
        let span = (y_hi - y_lo).max(0.0);
        let steps = ((span / r.max(1.0)).ceil() as usize + 1).max(2);
        for i in 0..steps {
            let t = if steps > 1 {
                i as f64 / (steps - 1) as f64
            } else {
                0.5
            };
            let sy = y_lo + t * span;
            if self.sphere_intersects(x, sy, z, r) {
                return true;
            }
        }
        false
    }
}

/// Split decoded terrain voxels into solid `Obb`s and swimmable water voxels.
pub fn terrain_voxels_to_obbs(
    voxels: &[TerrainVoxel],
    solid_threshold: f32,
) -> (Vec<Obb>, Vec<&TerrainVoxel>) {
    let mut solid_obbs = Vec::new();
    let mut water_voxels = Vec::new();
    let ident = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];
    for v in voxels {
        if v.occupancy >= solid_threshold {
            let occ = f64::from(v.occupancy.clamp(0.0, 1.0));
            let h = 4.0 * occ;
            let cy = (v.y - 2.0) + 0.5 * h;
            solid_obbs.push(Obb::new(
                Vec3 {
                    x: v.x,
                    y: cy,
                    z: v.z,
                },
                ident,
                Vec3 {
                    x: 4.0,
                    y: h,
                    z: 4.0,
                },
                "Terrain".into(),
                format!(
                    "Workspace.Terrain:{}({:.0},{:.0},{:.0})",
                    v.material, v.x, v.y, v.z
                ),
            ));
        }
        if v.water_occupancy >= solid_threshold && v.occupancy < 0.5 {
            water_voxels.push(v);
        }
    }
    (solid_obbs, water_voxels)
}

fn is_moving_platform_obb(obb: &Obb) -> bool {
    obb.rot[4] > 0.9 && obb.hx * 2.0 >= 3.0 && obb.hz * 2.0 >= 3.0 && obb.hy * 2.0 <= 3.5
}

pub(crate) fn expand_world<'a>(
    parts: &[PartSnapshot],
    terrain_voxels: &'a [TerrainVoxel],
    collider_group: Option<u8>,
    cg_table: Option<&CollisionGroupTable>,
    predict_horizon_s: f64,
) -> (Vec<Obb>, Vec<&'a TerrainVoxel>, usize) {
    let mut obbs = Vec::with_capacity(parts.len());
    let mut moving_parts_count = 0usize;
    for p in parts {
        if !is_part_solid(p, collider_group, cg_table) {
            continue;
        }
        let speed = world::part_speed(p);
        let is_moving = speed >= MOVING_SPEED_THRESHOLD;
        if is_moving {
            moving_parts_count += 1;
        }
        let part_obbs = Obb::from_part_hulls(p);
        for mut obb in part_obbs {
            if is_moving {
                obb.velocity = p.velocity;
                let is_plat = is_moving_platform_obb(&obb);
                let vel = p.velocity.expect("speed >= threshold");
                let center = Vec3 {
                    x: obb.cx,
                    y: obb.cy,
                    z: obb.cz,
                };
                let size = Vec3 {
                    x: obb.hx * 2.0,
                    y: obb.hy * 2.0,
                    z: obb.hz * 2.0,
                };
                let rot = obb.rot;
                let cls = obb.class_name.clone();
                let path = obb.path.clone();
                let obb_planes = obb.planes.clone();
                obbs.push(obb);
                if !is_plat && predict_horizon_s > 0.0 && speed > 1e-6 {
                    let sweep_dist = (speed * predict_horizon_s).min(MAX_SWEEP_DIST);
                    let steps = ((sweep_dist / 2.0).ceil() as usize).clamp(1, 6);
                    let vx = vel.x / speed;
                    let vy = vel.y / speed;
                    let vz = vel.z / speed;
                    for k in 1..=steps {
                        let d = sweep_dist * (k as f64 / steps as f64);
                        let mut ghost = Obb::new(
                            Vec3 {
                                x: center.x + vx * d,
                                y: center.y + vy * d,
                                z: center.z + vz * d,
                            },
                            rot,
                            size,
                            cls.clone(),
                            format!("{path}#sweep{k}"),
                        );
                        ghost.velocity = Some(vel);
                        ghost.is_swept_ghost = true;
                        ghost.planes = obb_planes.clone();
                        obbs.push(ghost);
                    }
                }
            } else {
                obbs.push(obb);
            }
        }
    }
    let (t_obbs, water) = terrain_voxels_to_obbs(terrain_voxels, 0.25);
    obbs.extend(t_obbs);
    (obbs, water, moving_parts_count)
}

// ---------------------------------------------------------------------------
// Tier 2: 2.5D Heightfield Grid
// ---------------------------------------------------------------------------

pub struct GridMap25D {
    pub origin_x: f64,
    pub origin_z: f64,
    pub cell_size: f64,
    pub nx: usize,
    pub nz: usize,
    pub heights: Vec<Option<f64>>,
    pub water_cells: Vec<bool>,
    obbs: Vec<Obb>,
    agent_radius: f64,
    step_height: f64,
    jump_height: f64,
    head_height: f64,
    max_drop: f64,
}

impl GridMap25D {
    pub fn build(
        obbs: Vec<Obb>,
        water_voxels: &[&TerrainVoxel],
        bounds_min: (f64, f64),
        bounds_max: (f64, f64),
        opts: &PlanOptions,
        start_y: Option<f64>,
    ) -> Self {
        let cell_size = opts.cell_size.max(0.25);
        let (min_x, min_z) = bounds_min;
        let (max_x, max_z) = bounds_max;
        let nx = (((max_x - min_x) / cell_size).ceil() as usize).max(1);
        let nz = (((max_z - min_z) / cell_size).ceil() as usize).max(1);

        let mut buckets: Vec<Vec<usize>> = vec![Vec::new(); nx * nz];
        let pad = opts.agent_radius;
        for (oi, obb) in obbs.iter().enumerate() {
            let ix0 = (((obb.aabb_min_x - pad - min_x) / cell_size).floor() as isize)
                .clamp(0, (nx - 1) as isize) as usize;
            let ix1 = (((obb.aabb_max_x + pad - min_x) / cell_size).floor() as isize)
                .clamp(0, (nx - 1) as isize) as usize;
            let iz0 = (((obb.aabb_min_z - pad - min_z) / cell_size).floor() as isize)
                .clamp(0, (nz - 1) as isize) as usize;
            let iz1 = (((obb.aabb_max_z + pad - min_z) / cell_size).floor() as isize)
                .clamp(0, (nz - 1) as isize) as usize;
            for iz in iz0..=iz1 {
                let row = iz * nx;
                for ix in ix0..=ix1 {
                    buckets[row + ix].push(oi);
                }
            }
        }

        let mut heights = vec![None; nx * nz];
        let y_cap = start_y
            .map(|y| y + opts.jump_height + opts.step_height)
            .unwrap_or(f64::INFINITY);

        let mut tops: Vec<f64> = Vec::new();
        for iz in 0..nz {
            let cz = min_z + (iz as f64 + 0.5) * cell_size;
            let row = iz * nx;
            for ix in 0..nx {
                let cx = min_x + (ix as f64 + 0.5) * cell_size;
                let cands = &buckets[row + ix];
                if cands.is_empty() {
                    continue;
                }
                tops.clear();
                for &oi in cands {
                    if obbs[oi].is_swept_ghost {
                        continue;
                    }
                    if let Some(ty) = obbs[oi].top_y_at(cx, cz) {
                        tops.push(ty);
                    }
                }
                if tops.is_empty() {
                    continue;
                }
                tops.sort_by(|a, b| b.partial_cmp(a).unwrap_or(Ordering::Equal));
                let mut chosen = None;
                // Prefer reachable surfaces at or below y_cap first, then any higher surface.
                for pass in 0..2 {
                    for &ty in &tops {
                        if (pass == 0 && ty > y_cap) || (pass == 1 && ty <= y_cap) {
                            continue;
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
                            chosen = Some(ty);
                            break;
                        }
                    }
                    if chosen.is_some() {
                        break;
                    }
                }
                heights[row + ix] = chosen;
            }
        }

        let mut water_cells = vec![false; nx * nz];
        for wv in water_voxels {
            let w_occ = f64::from(wv.water_occupancy.clamp(0.0, 1.0));
            let surf_y = (wv.y - 2.0) + 4.0 * w_occ;
            let ix0 = (((wv.x - 2.0 - min_x) / cell_size).floor() as isize)
                .clamp(0, (nx - 1) as isize) as usize;
            let ix1 = (((wv.x + 2.0 - min_x) / cell_size).floor() as isize)
                .clamp(0, (nx - 1) as isize) as usize;
            let iz0 = (((wv.z - 2.0 - min_z) / cell_size).floor() as isize)
                .clamp(0, (nz - 1) as isize) as usize;
            let iz1 = (((wv.z + 2.0 - min_z) / cell_size).floor() as isize)
                .clamp(0, (nz - 1) as isize) as usize;
            for iz in iz0..=iz1 {
                let row = iz * nx;
                for ix in ix0..=ix1 {
                    let cur = heights[row + ix];
                    if cur.is_none_or(|h| h < surf_y - 0.5) {
                        heights[row + ix] = Some(surf_y);
                        water_cells[row + ix] = true;
                    }
                }
            }
        }

        Self {
            origin_x: min_x,
            origin_z: min_z,
            cell_size,
            nx,
            nz,
            heights,
            water_cells,
            obbs,
            agent_radius: opts.agent_radius,
            step_height: opts.step_height,
            jump_height: opts.jump_height,
            head_height: opts.head_height,
            max_drop: opts.max_drop,
        }
    }

    pub fn world_to_cell(&self, x: f64, z: f64) -> (usize, usize) {
        let ix = (((x - self.origin_x) / self.cell_size).floor() as isize)
            .clamp(0, (self.nx - 1) as isize) as usize;
        let iz = (((z - self.origin_z) / self.cell_size).floor() as isize)
            .clamp(0, (self.nz - 1) as isize) as usize;
        (ix, iz)
    }

    pub fn cell_center(&self, ix: usize, iz: usize) -> (f64, f64) {
        (
            self.origin_x + (ix as f64 + 0.5) * self.cell_size,
            self.origin_z + (iz as f64 + 0.5) * self.cell_size,
        )
    }

    fn height_at(&self, ix: isize, iz: isize) -> Option<f64> {
        if ix >= 0 && ix < self.nx as isize && iz >= 0 && iz < self.nz as isize {
            self.heights[iz as usize * self.nx + ix as usize]
        } else {
            None
        }
    }

    fn is_water(&self, ix: usize, iz: usize) -> bool {
        self.water_cells[iz * self.nx + ix]
    }

    fn nearest_walkable(&self, ix: usize, iz: usize, max_ring: isize) -> Option<(usize, usize)> {
        if self.heights[iz * self.nx + ix].is_some() {
            return Some((ix, iz));
        }
        let ix_s = ix as isize;
        let iz_s = iz as isize;
        for r in 1..=max_ring {
            let mut best: Option<(isize, (usize, usize))> = None;
            for dz in -r..=r {
                for dx in -r..=r {
                    if dx.abs().max(dz.abs()) != r {
                        continue;
                    }
                    let cx = ix_s + dx;
                    let cz = iz_s + dz;
                    if self.height_at(cx, cz).is_some() {
                        let d = dx * dx + dz * dz;
                        if best.is_none_or(|(bd, _)| d < bd) {
                            best = Some((d, (cx as usize, cz as usize)));
                        }
                    }
                }
            }
            if let Some((_, cell)) = best {
                return Some(cell);
            }
        }
        None
    }

    fn has_line_of_sight(&self, a: (usize, usize), b: (usize, usize)) -> bool {
        let (ax, az) = self.cell_center(a.0, a.1);
        let (bx, bz) = self.cell_center(b.0, b.1);
        let Some(ah) = self.heights[a.1 * self.nx + a.0] else {
            return false;
        };
        let Some(bh) = self.heights[b.1 * self.nx + b.0] else {
            return false;
        };
        if (bh - ah).abs() > self.step_height {
            return false;
        }
        let a_water = self.is_water(a.0, a.1);
        let dist = (bx - ax).hypot(bz - az);
        let steps = ((dist / (self.cell_size * 0.5)).ceil() as usize).max(2);
        let mut prev_h = ah;
        for i in 1..=steps {
            let t = i as f64 / steps as f64;
            let (ix, iz) = self.world_to_cell(ax + t * (bx - ax), az + t * (bz - az));
            let Some(h) = self.heights[iz * self.nx + ix] else {
                return false;
            };
            if (h - prev_h).abs() > self.step_height || self.is_water(ix, iz) != a_water {
                return false;
            }
            prev_h = h;
        }
        true
    }

    fn smooth(&self, cells: &[(usize, usize)], jumps: &[bool]) -> Vec<Waypoint> {
        let to_wp = |c: (usize, usize), jump: bool| {
            let (cx, cz) = self.cell_center(c.0, c.1);
            let cy = self.heights[c.1 * self.nx + c.0].unwrap_or(0.0);
            Waypoint {
                x: cx,
                y: cy,
                z: cz,
                jump,
                double_jump: false,
                climb: false,
                swim: self.is_water(c.0, c.1),
                platform: None,
            }
        };
        if cells.len() <= 2 {
            return cells
                .iter()
                .zip(jumps.iter())
                .map(|(&c, &j)| to_wp(c, j))
                .collect();
        }
        let mut kept = vec![0usize];
        let mut i = 0usize;
        let n = cells.len();
        while i < n - 1 {
            let mut best = i + 1;
            for j in (i + 2)..n {
                if jumps[j - 1]
                    || jumps[j]
                    || self.is_water(cells[j].0, cells[j].1)
                        != self.is_water(cells[i].0, cells[i].1)
                {
                    break;
                }
                if self.has_line_of_sight(cells[i], cells[j]) {
                    best = j;
                } else {
                    break;
                }
            }
            kept.push(best);
            i = best;
        }
        kept.into_iter()
            .map(|idx| to_wp(cells[idx], jumps[idx]))
            .collect()
    }

    pub fn find_path(&self, start: Vec3, goal: Vec3, smooth: bool) -> Option<Vec<Waypoint>> {
        let (sx, sz) = self.world_to_cell(start.x, start.z);
        let (gx, gz) = self.world_to_cell(goal.x, goal.z);
        let sc = self.nearest_walkable(sx, sz, 4)?;
        let gc = self.nearest_walkable(gx, gz, 4)?;
        if sc == gc {
            let (cx, cz) = self.cell_center(gc.0, gc.1);
            return Some(vec![Waypoint {
                x: cx,
                y: self.heights[gc.1 * self.nx + gc.0].unwrap_or(0.0),
                z: cz,
                jump: false,
                double_jump: false,
                climb: false,
                swim: self.is_water(gc.0, gc.1),
                platform: None,
            }]);
        }

        let dirs: [(isize, isize, f64); 8] = [
            (1, 0, 1.0),
            (-1, 0, 1.0),
            (0, 1, 1.0),
            (0, -1, 1.0),
            (1, 1, std::f64::consts::SQRT_2),
            (1, -1, std::f64::consts::SQRT_2),
            (-1, 1, std::f64::consts::SQRT_2),
            (-1, -1, std::f64::consts::SQRT_2),
        ];
        let jump_dirs: [(isize, isize, f64); 4] =
            [(2, 0, 2.0), (-2, 0, 2.0), (0, 2, 2.0), (0, -2, 2.0)];

        let heuristic = |ix: usize, iz: usize| {
            let dx = ix as f64 - gc.0 as f64;
            let dz = iz as f64 - gc.1 as f64;
            dx.hypot(dz) * self.cell_size
        };

        let mut g_score: HashMap<(usize, usize), f64> = HashMap::new();
        let mut came_from: HashMap<(usize, usize), ((usize, usize), bool)> = HashMap::new();
        let mut closed: HashSet<(usize, usize)> = HashSet::new();
        let mut heap: BinaryHeap<(OrdF64, usize, (usize, usize))> = BinaryHeap::new();
        let mut counter = 0usize;

        g_score.insert(sc, 0.0);
        heap.push((OrdF64(heuristic(sc.0, sc.1)), 0, sc));

        while let Some((_, _, cur)) = heap.pop() {
            if !closed.insert(cur) {
                continue;
            }
            if cur == gc {
                let mut cells = Vec::new();
                let mut jumps = Vec::new();
                let mut node = cur;
                while let Some(&(prev, is_jump)) = came_from.get(&node) {
                    cells.push(node);
                    jumps.push(is_jump);
                    node = prev;
                }
                cells.push(sc);
                jumps.push(false);
                cells.reverse();
                jumps.reverse();
                if smooth {
                    return Some(self.smooth(&cells, &jumps));
                }
                return Some(
                    cells
                        .iter()
                        .zip(jumps.iter())
                        .map(|(&c, &j)| {
                            let (cx, cz) = self.cell_center(c.0, c.1);
                            Waypoint {
                                x: cx,
                                y: self.heights[c.1 * self.nx + c.0].unwrap_or(0.0),
                                z: cz,
                                jump: j,
                                double_jump: false,
                                climb: false,
                                swim: self.is_water(c.0, c.1),
                                platform: None,
                            }
                        })
                        .collect(),
                );
            }

            let Some(ch) = self.heights[cur.1 * self.nx + cur.0] else {
                continue;
            };
            let cg = g_score[&cur];

            for (dx, dz, mult) in dirs {
                let nxi = cur.0 as isize + dx;
                let nzi = cur.1 as isize + dz;
                let Some(nh) = self.height_at(nxi, nzi) else {
                    continue;
                };
                if dx != 0 && dz != 0 {
                    let Some(h1) = self.height_at(cur.0 as isize + dx, cur.1 as isize) else {
                        continue;
                    };
                    let Some(h2) = self.height_at(cur.0 as isize, cur.1 as isize + dz) else {
                        continue;
                    };
                    if h1 - ch > self.step_height || h2 - ch > self.step_height {
                        continue;
                    }
                }
                let dy = nh - ch;
                if dy > self.jump_height || dy < -self.max_drop {
                    continue;
                }
                let is_jump = dy > self.step_height;
                let mut step_cost = mult * self.cell_size;
                let nbr = (nxi as usize, nzi as usize);
                if self.is_water(nbr.0, nbr.1) {
                    step_cost *= 1.8;
                }
                if is_jump {
                    step_cost += 6.0 + dy * 1.2;
                } else if dy < -self.step_height {
                    step_cost += dy.abs() * 0.5;
                }
                let ng = cg + step_cost;
                if ng < g_score.get(&nbr).copied().unwrap_or(f64::INFINITY) {
                    g_score.insert(nbr, ng);
                    came_from.insert(nbr, (cur, is_jump));
                    counter += 1;
                    heap.push((OrdF64(ng + heuristic(nbr.0, nbr.1)), counter, nbr));
                }
            }

            // 2-cell jump edges across a 1-cell agent-radius moat onto jumpable ledges.
            for (dx, dz, mult) in jump_dirs {
                let nxi = cur.0 as isize + dx;
                let nzi = cur.1 as isize + dz;
                let Some(nh) = self.height_at(nxi, nzi) else {
                    continue;
                };
                let mid_x = cur.0 as isize + dx / 2;
                let mid_z = cur.1 as isize + dz / 2;
                if self.height_at(mid_x, mid_z).is_some() {
                    continue;
                }
                let dy = nh - ch;
                if dy <= self.step_height || dy > self.jump_height {
                    continue;
                }
                let (mcx, mcz) = self.cell_center(mid_x as usize, mid_z as usize);
                if self.obbs.iter().any(|obb| {
                    obb.blocks_capsule(mcx, mcz, nh, self.agent_radius * 0.6, 0.2, self.head_height)
                }) {
                    continue;
                }
                let nbr = (nxi as usize, nzi as usize);
                let ng = cg + mult * self.cell_size + 6.0 + dy * 1.2;
                if ng < g_score.get(&nbr).copied().unwrap_or(f64::INFINITY) {
                    g_score.insert(nbr, ng);
                    came_from.insert(nbr, (cur, true));
                    counter += 1;
                    heap.push((OrdF64(ng + heuristic(nbr.0, nbr.1)), counter, nbr));
                }
            }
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
    ) -> Result<()> {
        let mut h_min = f64::INFINITY;
        let mut h_max = f64::NEG_INFINITY;
        for h in self.heights.iter().flatten() {
            h_min = h_min.min(*h);
            h_max = h_max.max(*h);
        }
        if !h_min.is_finite() {
            h_min = 0.0;
            h_max = 1.0;
        }
        let h_span = (h_max - h_min).max(1e-6);

        let mut grid_rgb = vec![[30u8, 32, 38]; self.nx * self.nz];
        for (idx, h_opt) in self.heights.iter().enumerate() {
            if let Some(h) = h_opt {
                let t = ((*h - h_min) / h_span).clamp(0.0, 1.0);
                if self.water_cells[idx] {
                    grid_rgb[idx] = [
                        (35.0 + 40.0 * t) as u8,
                        (110.0 + 70.0 * t) as u8,
                        (195.0 + 55.0 * t) as u8,
                    ];
                } else {
                    grid_rgb[idx] = [
                        (45.0 + 90.0 * t) as u8,
                        (95.0 + 115.0 * t) as u8,
                        (115.0 + 120.0 * t) as u8,
                    ];
                }
            }
        }

        if let Some(wps) = waypoints {
            for pair in wps.windows(2) {
                let (a, b) = (&pair[0], &pair[1]);
                let dist = (b.x - a.x).hypot(b.z - a.z);
                let steps = ((dist / (self.cell_size * 0.5)).ceil() as usize).max(2);
                for s in 0..=steps {
                    let t = s as f64 / steps as f64;
                    let (ix, iz) = self.world_to_cell(a.x + t * (b.x - a.x), a.z + t * (b.z - a.z));
                    grid_rgb[iz * self.nx + ix] = [255, 195, 40];
                }
            }
            for wp in wps {
                let (ix, iz) = self.world_to_cell(wp.x, wp.z);
                grid_rgb[iz * self.nx + ix] = if wp.jump {
                    [255, 60, 220]
                } else if wp.swim {
                    [80, 220, 255]
                } else {
                    [255, 220, 80]
                };
            }
        }

        if let Some(s) = start {
            let (ix, iz) = self.world_to_cell(s.x, s.z);
            grid_rgb[iz * self.nx + ix] = [40, 240, 90];
        }
        if let Some(g) = goal {
            let (ix, iz) = self.world_to_cell(g.x, g.z);
            grid_rgb[iz * self.nx + ix] = [255, 55, 55];
        }

        let sc = scale.max(1);
        let w = self.nx as u32 * sc;
        let h = self.nz as u32 * sc;
        let mut img = RgbImage::new(w, h);
        for iz in 0..self.nz {
            for ix in 0..self.nx {
                let px = Rgb(grid_rgb[iz * self.nx + ix]);
                for sy in 0..sc {
                    for sx in 0..sc {
                        img.put_pixel(ix as u32 * sc + sx, iz as u32 * sc + sy, px);
                    }
                }
            }
        }
        img.save(path)
            .map_err(|e| Error::Other(format!("failed to save debug png {}: {e}", path.display())))
    }
}

// ---------------------------------------------------------------------------
// Tier 3: 3D Multi-Level Surface Graph (with TrussPart climbing & water swim)
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy)]
struct SurfaceNode {
    x: f64,
    y: f64,
    z: f64,
    swim: bool,
    climb: bool,
    platform_idx: Option<usize>,
}

#[derive(Debug, Clone, Copy)]
struct SurfaceEdge {
    to: usize,
    cost: f64,
    jump: bool,
    climb: bool,
    swim: bool,
}

pub struct SurfaceGraph3D {
    nodes: Vec<SurfaceNode>,
    edges: Vec<Vec<SurfaceEdge>>,
    platforms: Vec<String>,
    cell_size: f64,
    bucket_size: f64,
    node_buckets: HashMap<(i32, i32), Vec<usize>>,
}

impl SurfaceGraph3D {
    pub fn build(
        obbs: Vec<Obb>,
        water_voxels: &[&TerrainVoxel],
        opts: &PlanOptions,
        bounds_center: Option<Vec3>,
        bounds_radius: Option<f64>,
    ) -> Self {
        let cell_size = opts.cell_size.max(2.0);
        let obb_bin = (cell_size * 4.0).max(4.0);
        let pad = opts.agent_radius;
        let mut obb_buckets: HashMap<(i32, i32), Vec<usize>> = HashMap::new();
        let mut huge_obbs: Vec<usize> = Vec::new();

        for (idx, obb) in obbs.iter().enumerate() {
            let bx0 = ((obb.aabb_min_x - pad) / obb_bin).floor() as i32;
            let bx1 = ((obb.aabb_max_x + pad) / obb_bin).floor() as i32;
            let bz0 = ((obb.aabb_min_z - pad) / obb_bin).floor() as i32;
            let bz1 = ((obb.aabb_max_z + pad) / obb_bin).floor() as i32;
            let count =
                (i64::from(bx1) - i64::from(bx0) + 1) * (i64::from(bz1) - i64::from(bz0) + 1);
            if count > 4000 {
                huge_obbs.push(idx);
                continue;
            }
            for bz in bz0..=bz1 {
                for bx in bx0..=bx1 {
                    obb_buckets.entry((bx, bz)).or_default().push(idx);
                }
            }
        }

        let capsule_blocked = |x: f64, y: f64, z: f64, ignore_idx: Option<usize>| -> bool {
            let bx = (x / obb_bin).floor() as i32;
            let bz = (z / obb_bin).floor() as i32;
            if let Some(list) = obb_buckets.get(&(bx, bz)) {
                for &idx in list {
                    if ignore_idx != Some(idx)
                        && obbs[idx].blocks_capsule(
                            x,
                            z,
                            y,
                            opts.agent_radius,
                            opts.step_height,
                            opts.head_height,
                        )
                    {
                        return true;
                    }
                }
            }
            for &idx in &huge_obbs {
                if ignore_idx != Some(idx)
                    && obbs[idx].blocks_capsule(
                        x,
                        z,
                        y,
                        opts.agent_radius,
                        opts.step_height,
                        opts.head_height,
                    )
                {
                    return true;
                }
            }
            false
        };

        let mut nodes: Vec<SurfaceNode> = Vec::new();
        let mut platforms: Vec<String> = Vec::new();
        let mut truss_links: Vec<(usize, usize, f64)> = Vec::new();
        let max_samples_per_part = 2500.0_f64;

        for (obb_idx, obb) in obbs.iter().enumerate() {
            if obb.is_swept_ghost {
                continue;
            }
            // TrussPart ladders generate climb base/top node pairs.
            if obb.class_name == "TrussPart" && obb.hy * 2.0 >= 4.0 && obb.rot[4] > 0.9 {
                let bot_y = obb.cy - obb.hy;
                let top_y = obb.cy + obb.hy;
                let height = top_y - bot_y;
                if let (Some(bc), Some(br)) = (bounds_center, bounds_radius) {
                    if (obb.cx - bc.x).hypot(obb.cz - bc.z) > br + cell_size {
                        continue;
                    }
                }
                let mut base_ids = Vec::new();
                for (dx, dz) in [
                    (obb.hx + opts.agent_radius * 0.65, 0.0),
                    (-(obb.hx + opts.agent_radius * 0.65), 0.0),
                    (0.0, obb.hz + opts.agent_radius * 0.65),
                    (0.0, -(obb.hz + opts.agent_radius * 0.65)),
                ] {
                    let (wx, _, wz) = obb.local_to_world(dx, -obb.hy, dz);
                    if !capsule_blocked(wx, bot_y, wz, Some(obb_idx)) {
                        let id = nodes.len();
                        nodes.push(SurfaceNode {
                            x: wx,
                            y: bot_y,
                            z: wz,
                            swim: false,
                            climb: true,
                            platform_idx: None,
                        });
                        base_ids.push(id);
                    }
                }
                if base_ids.is_empty() {
                    let id = nodes.len();
                    nodes.push(SurfaceNode {
                        x: obb.cx,
                        y: bot_y,
                        z: obb.cz,
                        swim: false,
                        climb: true,
                        platform_idx: None,
                    });
                    base_ids.push(id);
                }

                let top_id = nodes.len();
                nodes.push(SurfaceNode {
                    x: obb.cx,
                    y: top_y,
                    z: obb.cz,
                    swim: false,
                    climb: true,
                    platform_idx: None,
                });
                let mut top_ids = vec![top_id];
                for (dx, dz) in [
                    (obb.hx + opts.agent_radius * 0.65, 0.0),
                    (-(obb.hx + opts.agent_radius * 0.65), 0.0),
                    (0.0, obb.hz + opts.agent_radius * 0.65),
                    (0.0, -(obb.hz + opts.agent_radius * 0.65)),
                ] {
                    let (wx, _, wz) = obb.local_to_world(dx, obb.hy, dz);
                    if !capsule_blocked(wx, top_y, wz, Some(obb_idx)) {
                        let id = nodes.len();
                        nodes.push(SurfaceNode {
                            x: wx,
                            y: top_y,
                            z: wz,
                            swim: false,
                            climb: true,
                            platform_idx: None,
                        });
                        top_ids.push(id);
                    }
                }

                let climb_cost = height * 1.1;
                for &b in &base_ids {
                    for &t in &top_ids {
                        truss_links.push((b, t, climb_cost));
                        truss_links.push((t, b, height * 0.8));
                    }
                }
                continue;
            }

            if obb.rot[4] < 0.5 || obb.hx * 2.0 < 0.5 || obb.hz * 2.0 < 0.5 {
                continue;
            }
            let platform_idx = if obb.velocity.is_some() && is_moving_platform_obb(obb) {
                let pidx = platforms.len();
                let base_path = obb.path.split('#').next().unwrap_or(&obb.path).to_string();
                platforms.push(base_path);
                Some(pidx)
            } else {
                None
            };
            let mut lx_min = -obb.hx;
            let mut lx_max = obb.hx;
            let mut lz_min = -obb.hz;
            let mut lz_max = obb.hz;
            if let (Some(bc), Some(br)) = (bounds_center, bounds_radius) {
                let (clx, _, clz) = obb.world_to_local(bc.x, bc.y, bc.z);
                let r_pad = br + cell_size;
                lx_min = lx_min.max(clx - r_pad);
                lx_max = lx_max.min(clx + r_pad);
                lz_min = lz_min.max(clz - r_pad);
                lz_max = lz_max.min(clz + r_pad);
                if lx_min > lx_max || lz_min > lz_max {
                    continue;
                }
            }
            let span_x = lx_max - lx_min;
            let span_z = lz_max - lz_min;
            let step_x = cell_size.max(span_x / max_samples_per_part.sqrt());
            let step_z = cell_size.max(span_z / max_samples_per_part.sqrt());
            let count_x = ((span_x / step_x).floor() as usize + 1).max(1);
            let count_z = ((span_z / step_z).floor() as usize + 1).max(1);

            let xs: Vec<f64> = if count_x == 1 {
                vec![0.5 * (lx_min + lx_max)]
            } else {
                let margin = (opts.agent_radius * 0.4).min(obb.hx * 0.3);
                let lo = lx_min.max(-obb.hx + margin);
                let hi = lx_max.min(obb.hx - margin);
                (0..count_x)
                    .map(|i| lo + (hi - lo) * (i as f64 / (count_x - 1) as f64))
                    .collect()
            };
            let zs: Vec<f64> = if count_z == 1 {
                vec![0.5 * (lz_min + lz_max)]
            } else {
                let margin = (opts.agent_radius * 0.4).min(obb.hz * 0.3);
                let lo = lz_min.max(-obb.hz + margin);
                let hi = lz_max.min(obb.hz - margin);
                (0..count_z)
                    .map(|j| lo + (hi - lo) * (j as f64 / (count_z - 1) as f64))
                    .collect()
            };

            for &lz in &zs {
                for &lx in &xs {
                    let ly = if obb.class_name == "WedgePart" && obb.hz > 1e-6 {
                        obb.hy * (lz / obb.hz).clamp(-1.0, 1.0)
                    } else {
                        obb.hy
                    };
                    let (wx, wy, wz) = obb.local_to_world(lx, ly, lz);
                    if let (Some(bc), Some(br)) = (bounds_center, bounds_radius) {
                        if (wx - bc.x).hypot(wz - bc.z) > br {
                            continue;
                        }
                    }
                    if !capsule_blocked(wx, wy, wz, Some(obb_idx)) {
                        nodes.push(SurfaceNode {
                            x: wx,
                            y: wy,
                            z: wz,
                            swim: false,
                            climb: false,
                            platform_idx,
                        });
                    }
                }
            }

            // Sample bridge nodes shifted slightly along a moving platform's velocity
            // axis so StartLedge <-> Platform <-> EndLedge stays linked across its swing.
            if let (Some(pidx), Some(vel)) = (platform_idx, obb.velocity) {
                let speed = (vel.x * vel.x + vel.y * vel.y + vel.z * vel.z).sqrt();
                if speed > 1e-6 {
                    let shift = (speed * 0.6).min(6.0);
                    let dx = (vel.x / speed) * shift;
                    let dz = (vel.z / speed) * shift;
                    for sign in [-1.0_f64, 1.0_f64] {
                        let wx = obb.cx + dx * sign;
                        let wy = obb.cy + obb.hy;
                        let wz = obb.cz + dz * sign;
                        if !capsule_blocked(wx, wy, wz, Some(obb_idx)) {
                            nodes.push(SurfaceNode {
                                x: wx,
                                y: wy,
                                z: wz,
                                swim: false,
                                climb: false,
                                platform_idx: Some(pidx),
                            });
                        }
                    }
                }
            }
        }

        // Add swimmable water surface nodes where no solid surface sits above them.
        for wv in water_voxels {
            let w_occ = f64::from(wv.water_occupancy.clamp(0.0, 1.0));
            let surf_y = (wv.y - 2.0) + 4.0 * w_occ;
            if let (Some(bc), Some(br)) = (bounds_center, bounds_radius) {
                if (wv.x - bc.x).hypot(wv.z - bc.z) > br {
                    continue;
                }
            }
            if !capsule_blocked(wv.x, surf_y, wv.z, None) {
                nodes.push(SurfaceNode {
                    x: wv.x,
                    y: surf_y,
                    z: wv.z,
                    swim: true,
                    climb: false,
                    platform_idx: None,
                });
            }
        }

        let plat_bonus = if platforms.is_empty() { 0.0 } else { 6.0 };
        let link_range = opts.jump_gap.max(cell_size * 2.0) + plat_bonus;
        let bsize = link_range.max(1.0);
        let mut buckets: HashMap<(i32, i32), Vec<usize>> = HashMap::new();
        for (idx, n) in nodes.iter().enumerate() {
            let key = ((n.x / bsize).floor() as i32, (n.z / bsize).floor() as i32);
            buckets.entry(key).or_default().push(idx);
        }

        let walk_range = (cell_size * 1.65).max(4.5);
        let drop_range = cell_size * 2.0;
        let mut edges: Vec<Vec<SurfaceEdge>> = vec![Vec::new(); nodes.len()];

        for (from, to, cost) in truss_links {
            edges[from].push(SurfaceEdge {
                to,
                cost,
                jump: false,
                climb: true,
                swim: false,
            });
        }

        for i in 0..nodes.len() {
            let a = nodes[i];
            let bx = (a.x / bsize).floor() as i32;
            let bz = (a.z / bsize).floor() as i32;
            for dz_b in -1..=1 {
                for dx_b in -1..=1 {
                    let Some(cands) = buckets.get(&(bx + dx_b, bz + dz_b)) else {
                        continue;
                    };
                    for &j in cands {
                        if i == j {
                            continue;
                        }
                        let b = nodes[j];
                        let hdist = (b.x - a.x).hypot(b.z - a.z);
                        let is_plat_link = a.platform_idx.is_some() || b.platform_idx.is_some();
                        let max_jump = opts.jump_gap + if is_plat_link { 6.0 } else { 0.0 };
                        if hdist < 0.05 || hdist > max_jump.max(link_range) {
                            continue;
                        }
                        let dy = b.y - a.y;
                        if dy > opts.jump_height || dy < -opts.max_drop {
                            continue;
                        }
                        let mid_x = 0.5 * (a.x + b.x);
                        let mid_z = 0.5 * (a.z + b.z);
                        let is_swim = a.swim || b.swim;
                        if hdist <= walk_range && dy >= -opts.step_height && dy <= opts.step_height
                        {
                            if !capsule_blocked(mid_x, a.y.max(b.y), mid_z, None) {
                                let mult = if is_swim { 1.8 } else { 1.0 };
                                edges[i].push(SurfaceEdge {
                                    to: j,
                                    cost: (hdist + dy.abs() * 0.25) * mult,
                                    jump: false,
                                    climb: false,
                                    swim: is_swim,
                                });
                            }
                        } else if hdist <= drop_range
                            && dy >= -opts.max_drop
                            && dy < -opts.step_height
                        {
                            if !capsule_blocked(mid_x, a.y, mid_z, None)
                                && !capsule_blocked(b.x, a.y, b.z, None)
                            {
                                edges[i].push(SurfaceEdge {
                                    to: j,
                                    cost: hdist + dy.abs() * 0.5,
                                    jump: false,
                                    climb: false,
                                    swim: is_swim,
                                });
                            }
                        } else if hdist <= max_jump && dy >= -2.0 && dy <= opts.jump_height {
                            let apex_y = a.y.max(b.y) + 1.5;
                            if !capsule_blocked(mid_x, apex_y, mid_z, None) {
                                edges[i].push(SurfaceEdge {
                                    to: j,
                                    cost: hdist
                                        + 6.0
                                        + dy.max(0.0) * 1.2
                                        + (hdist - walk_range).max(0.0) * 0.8,
                                    jump: true,
                                    climb: false,
                                    swim: is_swim,
                                });
                            }
                        }
                    }
                }
            }
        }

        let bucket_size = (cell_size * 2.0).max(1.0);
        let mut node_buckets: HashMap<(i32, i32), Vec<usize>> = HashMap::new();
        for (idx, n) in nodes.iter().enumerate() {
            let key = (
                (n.x / bucket_size).floor() as i32,
                (n.z / bucket_size).floor() as i32,
            );
            node_buckets.entry(key).or_default().push(idx);
        }

        Self {
            nodes,
            edges,
            platforms,
            cell_size,
            bucket_size,
            node_buckets,
        }
    }

    /// Returns `true` if vertically overlapping surfaces, a `TrussPart` climb
    /// node, or a moving platform node exists within `radius` of `pos`.
    pub fn has_overlapping_levels(&self, pos: Vec3, radius: f64) -> bool {
        let mut bins: HashMap<(i32, i32), Vec<f64>> = HashMap::new();
        let r2 = radius * radius;
        let bsize = self.cell_size.max(1.0);
        for n in &self.nodes {
            let dx = n.x - pos.x;
            let dz = n.z - pos.z;
            if dx * dx + dz * dz > r2 {
                continue;
            }
            if n.climb || n.platform_idx.is_some() {
                return true;
            }
            let key = ((n.x / bsize).floor() as i32, (n.z / bsize).floor() as i32);
            let ys = bins.entry(key).or_default();
            if ys.iter().any(|&py| (n.y - py).abs() >= 4.0) {
                return true;
            }
            ys.push(n.y);
        }
        false
    }

    fn nearest_node(&self, pos: Vec3) -> Option<usize> {
        let bx = (pos.x / self.bucket_size).floor() as i32;
        let bz = (pos.z / self.bucket_size).floor() as i32;
        let mut best: Option<(f64, usize)> = None;
        for r in 0i32..=5 {
            for dz in -r..=r {
                for dx in -r..=r {
                    if r > 0 && dx.abs().max(dz.abs()) != r {
                        continue;
                    }
                    if let Some(list) = self.node_buckets.get(&(bx + dx, bz + dz)) {
                        for &idx in list {
                            let n = self.nodes[idx];
                            let score =
                                (n.x - pos.x).hypot(n.z - pos.z) + 2.0 * (n.y - pos.y).abs();
                            if best.is_none_or(|(bs, _)| score < bs) {
                                best = Some((score, idx));
                            }
                        }
                    }
                }
            }
            if let Some((_, idx)) = best {
                return Some(idx);
            }
        }
        for (idx, n) in self.nodes.iter().enumerate() {
            let score = (n.x - pos.x).hypot(n.z - pos.z) + 2.0 * (n.y - pos.y).abs();
            if best.is_none_or(|(bs, _)| score < bs) {
                best = Some((score, idx));
            }
        }
        best.map(|(_, idx)| idx)
    }

    pub fn find_path(&self, start: Vec3, goal: Vec3) -> Option<Vec<Waypoint>> {
        if self.nodes.is_empty() {
            return None;
        }
        let s_idx = self.nearest_node(start)?;
        let g_idx = self.nearest_node(goal)?;
        if s_idx == g_idx {
            let n = self.nodes[g_idx];
            return Some(vec![Waypoint {
                x: n.x,
                y: n.y,
                z: n.z,
                jump: false,
                double_jump: false,
                climb: n.climb,
                swim: n.swim,
                platform: n.platform_idx.map(|i| self.platforms[i].clone()),
            }]);
        }

        let gn = self.nodes[g_idx];
        let heuristic = |idx: usize| {
            let n = self.nodes[idx];
            let dx = n.x - gn.x;
            let dy = n.y - gn.y;
            let dz = n.z - gn.z;
            (dx * dx + dy * dy + dz * dz).sqrt()
        };

        let mut g_score: HashMap<usize, f64> = HashMap::new();
        let mut came_from: HashMap<usize, (usize, SurfaceEdge)> = HashMap::new();
        let mut closed: HashSet<usize> = HashSet::new();
        let mut heap: BinaryHeap<(OrdF64, usize, usize)> = BinaryHeap::new();
        let mut counter = 0usize;

        g_score.insert(s_idx, 0.0);
        heap.push((OrdF64(heuristic(s_idx)), 0, s_idx));

        while let Some((_, _, cur)) = heap.pop() {
            if !closed.insert(cur) {
                continue;
            }
            if cur == g_idx {
                let mut out = Vec::new();
                let mut node = cur;
                while let Some(&(prev, edge)) = came_from.get(&node) {
                    let n = self.nodes[node];
                    out.push(Waypoint {
                        x: n.x,
                        y: n.y,
                        z: n.z,
                        jump: edge.jump,
                        double_jump: false,
                        climb: edge.climb,
                        swim: edge.swim || n.swim,
                        platform: n.platform_idx.map(|i| self.platforms[i].clone()),
                    });
                    node = prev;
                }
                let sn = self.nodes[s_idx];
                out.push(Waypoint {
                    x: sn.x,
                    y: sn.y,
                    z: sn.z,
                    jump: false,
                    double_jump: false,
                    climb: false,
                    swim: sn.swim,
                    platform: sn.platform_idx.map(|i| self.platforms[i].clone()),
                });
                out.reverse();
                return Some(out);
            }
            let cg = g_score[&cur];
            for &edge in &self.edges[cur] {
                if closed.contains(&edge.to) {
                    continue;
                }
                let ng = cg + edge.cost;
                if ng < g_score.get(&edge.to).copied().unwrap_or(f64::INFINITY) {
                    g_score.insert(edge.to, ng);
                    came_from.insert(edge.to, (cur, edge));
                    counter += 1;
                    heap.push((OrdF64(ng + heuristic(edge.to)), counter, edge.to));
                }
            }
        }
        None
    }
}

// ---------------------------------------------------------------------------
// High-level planners
// ---------------------------------------------------------------------------

/// Compute a local sliding planning window around `start` shifted toward `goal`.
pub(crate) fn sliding_window_bounds(
    start: Vec3,
    goal: Vec3,
    max_window: f64,
) -> (Vec3, (f64, f64), (f64, f64)) {
    let win = max_window.max(24.0);
    let dx = goal.x - start.x;
    let dz = goal.z - start.z;
    let dist_h = dx.hypot(dz).max(1e-6);
    // Shift window center 0.35*win toward goal while keeping >=0.45*win margin behind start.
    let shift = (win * 0.35).min(win * 0.55);
    let cx = start.x + (dx / dist_h) * shift;
    let cz = start.z + (dz / dist_h) * shift;
    let cy = start.y;
    (
        Vec3 {
            x: cx,
            y: cy,
            z: cz,
        },
        (cx - win, cz - win),
        (cx + win, cz + win),
    )
}

/// Plan a route from pre-collected world geometry.
pub fn plan_from_world(
    start: Vec3,
    goal: Vec3,
    parts: &[PartSnapshot],
    terrain_voxels: &[TerrainVoxel],
    collider_group: Option<u8>,
    cg_table: Option<&CollisionGroupTable>,
    opts: &PlanOptions,
) -> PlanResult {
    let t0 = Instant::now();
    let (mut obbs, water_voxels, moving_parts_count) = expand_world(
        parts,
        terrain_voxels,
        collider_group,
        cg_table,
        opts.predict_horizon_s,
    );
    // Inject runtime-learned temporary blocked points as solid 4x8x4 boxes.
    let ident = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];
    for (i, bp) in opts.blocked_points.iter().enumerate() {
        obbs.push(Obb::new(
            Vec3 {
                x: bp.x,
                y: bp.y + 2.0,
                z: bp.z,
            },
            ident,
            Vec3 {
                x: 4.0,
                y: 8.0,
                z: 4.0,
            },
            "Part".into(),
            format!("Blocked#{i}"),
        ));
    }

    let (chosen_mode, path, partial) = match opts.mode {
        NavMode::Direct => (
            NavMode::Direct,
            Some(vec![Waypoint::new(goal.x, goal.y, goal.z)]),
            false,
        ),
        NavMode::Surface3D => {
            let mut s_opts = opts.clone();
            s_opts.cell_size = opts.cell_size.max(3.0);
            let center = Vec3 {
                x: 0.5 * (start.x + goal.x),
                y: 0.5 * (start.y + goal.y),
                z: 0.5 * (start.z + goal.z),
            };
            let radius = 60.0_f64.max(0.5 * (goal.x - start.x).hypot(goal.z - start.z) + 30.0);
            let graph =
                SurfaceGraph3D::build(obbs, &water_voxels, &s_opts, Some(center), Some(radius));
            (NavMode::Surface3D, graph.find_path(start, goal), false)
        }
        NavMode::Grid25D => {
            let pad = opts.bounds_pad;
            let bmin = (start.x.min(goal.x) - pad, start.z.min(goal.z) - pad);
            let bmax = (start.x.max(goal.x) + pad, start.z.max(goal.z) + pad);
            let grid = GridMap25D::build(obbs, &water_voxels, bmin, bmax, opts, Some(start.y));
            let found = grid.find_path(start, goal, true);
            if let Some(ref png) = opts.debug_png {
                let _ = grid.save_debug_png(png, found.as_deref(), Some(start), Some(goal), 4);
            }
            (NavMode::Grid25D, found, false)
        }
        NavMode::NavMesh3D => {
            let dist_h = (goal.x - start.x).hypot(goal.z - start.z);
            let (bmin, bmax, goal_in_box) = if let Some(win) = opts.max_window {
                if dist_h > win * 0.75 {
                    let (_wc, wmin, wmax) = sliding_window_bounds(start, goal, win);
                    let in_box = goal.x >= wmin.0
                        && goal.x <= wmax.0
                        && goal.z >= wmin.1
                        && goal.z <= wmax.1;
                    (wmin, wmax, in_box)
                } else {
                    let pad = opts.bounds_pad.max((dist_h * 0.35).clamp(32.0, 120.0));
                    (
                        (start.x.min(goal.x) - pad, start.z.min(goal.z) - pad),
                        (start.x.max(goal.x) + pad, start.z.max(goal.z) + pad),
                        true,
                    )
                }
            } else {
                let pad = opts.bounds_pad.max((dist_h * 0.35).clamp(32.0, 120.0));
                (
                    (start.x.min(goal.x) - pad, start.z.min(goal.z) - pad),
                    (start.x.max(goal.x) + pad, start.z.max(goal.z) + pad),
                    true,
                )
            };
            let mesh = crate::navmesh3d::VoxelNavMesh3D::build(
                obbs.clone(),
                &water_voxels,
                bmin,
                bmax,
                opts,
            );
            // Pass 1: try exact path in the local tight window first (fast, high resolution).
            if let Some((wps, false)) = mesh.find_path_with_budget(start, goal, true, false, 45_000)
            {
                if let Some(ref png) = opts.debug_png {
                    let _ = mesh.save_debug_png(png, Some(&wps), Some(start), Some(goal), 4);
                }
                (NavMode::NavMesh3D, Some(wps), false)
            } else if goal_in_box {
                // Pass 2: auto-expand around goal (plus start margin) at coarser cell_size
                // to discover distant ramps, stairs, or bridges quickly.
                let goal_pad = opts.bounds_pad.max(210.0);
                let start_pad = opts.bounds_pad.max(90.0);
                let wide_bmin = (
                    (goal.x - goal_pad).min(start.x - start_pad),
                    (goal.z - goal_pad).min(start.z - start_pad),
                );
                let wide_bmax = (
                    (goal.x + goal_pad).max(start.x + start_pad),
                    (goal.z + goal_pad).max(start.z + start_pad),
                );
                let mut wide_opts = opts.clone();
                wide_opts.cell_size = opts.cell_size.max(3.0);
                let wide_mesh = crate::navmesh3d::VoxelNavMesh3D::build(
                    obbs.clone(),
                    &water_voxels,
                    wide_bmin,
                    wide_bmax,
                    &wide_opts,
                );
                let wide_res = wide_mesh.find_path_with_options(
                    start,
                    goal,
                    true,
                    opts.allow_partial,
                    80_000,
                    1.25,
                );
                if let Some((wps, false)) = wide_res {
                    if let Some(ref png) = opts.debug_png {
                        let _ =
                            wide_mesh.save_debug_png(png, Some(&wps), Some(start), Some(goal), 4);
                    }
                    (NavMode::NavMesh3D, Some(wps), false)
                } else if opts.allow_partial {
                    let p1 = mesh.find_path_with_budget(start, goal, true, true, 45_000);
                    let score_end = |wps: &[Waypoint]| -> f64 {
                        match wps.last() {
                            Some(last) => {
                                (last.x - goal.x).hypot(last.z - goal.z)
                                    + (last.y - goal.y).abs() * 1.4
                            }
                            None => f64::INFINITY,
                        }
                    };
                    let best = match (p1, wide_res) {
                        (Some((w1, _)), Some((w2, _))) => {
                            if score_end(&w2) < score_end(&w1) {
                                Some((w2, true))
                            } else {
                                Some((w1, false))
                            }
                        }
                        (Some((w1, _)), None) => Some((w1, false)),
                        (None, Some((w2, _))) => Some((w2, true)),
                        (None, None) => None,
                    };
                    if let Some((wps, from_wide)) = best {
                        if let Some(ref png) = opts.debug_png {
                            if from_wide {
                                let _ = wide_mesh.save_debug_png(
                                    png,
                                    Some(&wps),
                                    Some(start),
                                    Some(goal),
                                    4,
                                );
                            } else {
                                let _ = mesh.save_debug_png(
                                    png,
                                    Some(&wps),
                                    Some(start),
                                    Some(goal),
                                    4,
                                );
                            }
                        }
                        (NavMode::NavMesh3D, Some(wps), true)
                    } else {
                        if let Some(ref png) = opts.debug_png {
                            let _ = wide_mesh.save_debug_png(png, None, Some(start), Some(goal), 4);
                        }
                        (NavMode::NavMesh3D, None, false)
                    }
                } else {
                    // Fall back to Grid25D on the exact same already-snapshotted world.
                    let grid =
                        GridMap25D::build(obbs, &water_voxels, bmin, bmax, opts, Some(start.y));
                    let fallback = grid.find_path(start, goal, true);
                    if let Some(ref png) = opts.debug_png {
                        if let Some(ref wps) = fallback {
                            let _ = grid.save_debug_png(png, Some(wps), Some(start), Some(goal), 4);
                        } else {
                            let _ = wide_mesh.save_debug_png(png, None, Some(start), Some(goal), 4);
                        }
                    }
                    if fallback.is_some() {
                        (NavMode::Grid25D, fallback, false)
                    } else {
                        (NavMode::NavMesh3D, None, false)
                    }
                }
            } else if let Some((wps, is_partial)) =
                mesh.find_path_with_budget(start, goal, true, opts.allow_partial, 45_000)
            {
                if let Some(ref png) = opts.debug_png {
                    let _ = mesh.save_debug_png(png, Some(&wps), Some(start), Some(goal), 4);
                }
                (NavMode::NavMesh3D, Some(wps), is_partial)
            } else {
                if let Some(ref png) = opts.debug_png {
                    let _ = mesh.save_debug_png(png, None, Some(start), Some(goal), 4);
                }
                (NavMode::NavMesh3D, None, false)
            }
        }
        NavMode::Auto => {
            let mut s_opts = opts.clone();
            s_opts.cell_size = opts.cell_size.max(3.0);
            let center = Vec3 {
                x: 0.5 * (start.x + goal.x),
                y: 0.5 * (start.y + goal.y),
                z: 0.5 * (start.z + goal.z),
            };
            let radius = 40.0_f64.max(0.5 * (goal.x - start.x).hypot(goal.z - start.z) + 24.0);
            let graph = SurfaceGraph3D::build(
                obbs.clone(),
                &water_voxels,
                &s_opts,
                Some(center),
                Some(radius),
            );
            if graph.has_overlapping_levels(start, 40.0) || graph.has_overlapping_levels(goal, 40.0)
            {
                if let Some(p) = graph.find_path(start, goal) {
                    return PlanResult {
                        found: true,
                        partial: false,
                        mode: NavMode::Surface3D.as_str().into(),
                        start,
                        goal,
                        waypoints: p,
                        duration_ms: t0.elapsed().as_secs_f64() * 1000.0,
                        parts_count: parts.len(),
                        voxels_count: terrain_voxels.len(),
                        moving_parts_count,
                    };
                }
            }
            let pad = opts.bounds_pad;
            let bmin = (start.x.min(goal.x) - pad, start.z.min(goal.z) - pad);
            let bmax = (start.x.max(goal.x) + pad, start.z.max(goal.z) + pad);
            let grid =
                GridMap25D::build(obbs.clone(), &water_voxels, bmin, bmax, opts, Some(start.y));
            if let Some(wps) = grid.find_path(start, goal, true) {
                if let Some(ref png) = opts.debug_png {
                    let _ = grid.save_debug_png(png, Some(&wps), Some(start), Some(goal), 4);
                }
                (NavMode::Grid25D, Some(wps), false)
            } else {
                // Fall back to VoxelNavMesh3D on the same snapshot when Grid25D fails.
                let mesh =
                    crate::navmesh3d::VoxelNavMesh3D::build(obbs, &water_voxels, bmin, bmax, opts);
                let found =
                    mesh.find_path_with_budget(start, goal, true, opts.allow_partial, 45_000);
                if let Some(ref png) = opts.debug_png {
                    if let Some((ref wps, _)) = found {
                        let _ = mesh.save_debug_png(png, Some(wps), Some(start), Some(goal), 4);
                    } else {
                        let _ = grid.save_debug_png(png, None, Some(start), Some(goal), 4);
                    }
                }
                if let Some((wps, is_partial)) = found {
                    (NavMode::NavMesh3D, Some(wps), is_partial)
                } else {
                    (NavMode::Grid25D, None, false)
                }
            }
        }
    };

    let (found, waypoints) = match path {
        Some(wps) => (true, wps),
        None => (false, Vec::new()),
    };

    PlanResult {
        found,
        partial,
        mode: chosen_mode.as_str().into(),
        start,
        goal,
        waypoints,
        duration_ms: t0.elapsed().as_secs_f64() * 1000.0,
        parts_count: parts.len(),
        voxels_count: terrain_voxels.len(),
        moving_parts_count,
    }
}

fn read_vec3_prop<R: MemReader>(
    mem: &R,
    offsets: &Offsets,
    data_model: u64,
    path: &str,
    prop: &str,
) -> Result<Vec3> {
    match props::get(mem, offsets, data_model, path, prop)? {
        GetResult::Supported { value, .. } => {
            let (Some(x), Some(y), Some(z)) = (
                value["x"].as_f64(),
                value["y"].as_f64(),
                value["z"].as_f64(),
            ) else {
                return Err(Error::Other(format!(
                    "{path}.{prop} did not decode to a Vector3"
                )));
            };
            Ok(Vec3 { x, y, z })
        }
        GetResult::Unsupported {
            class, property, ..
        } => Err(Error::Other(format!(
            "{class}.{property} is not supported on this client"
        ))),
    }
}

pub(crate) fn resolve_character_path<R: MemReader>(
    mem: &R,
    offsets: &Offsets,
    data_model: u64,
    player_name: Option<&str>,
) -> Option<String> {
    let query_result = match player_name {
        Some(name) => props::get(
            mem,
            offsets,
            data_model,
            &format!("Players.{name}"),
            "Character",
        ),
        None => props::get(mem, offsets, data_model, "Players", "LocalPlayer.Character"),
    };
    if let Ok(GetResult::Supported { value, .. }) = query_result {
        if let Some(path) = value
            .get("path")
            .and_then(|v| v.as_str())
            .filter(|s| !s.is_empty())
        {
            return Some(path.to_string());
        }
    }
    player_name.map(|p| format!("Workspace.{p}"))
}

pub(crate) fn resolve_local_player_name<R: MemReader>(
    mem: &R,
    offsets: &Offsets,
    data_model: u64,
) -> Option<String> {
    if let Ok(GetResult::Supported { value, .. }) =
        props::get(mem, offsets, data_model, "Players", "LocalPlayer.Name")
    {
        if let Some(name) = value.as_str().filter(|s| !s.is_empty()) {
            return Some(name.to_string());
        }
    }
    let players_addr = datamodel::resolve_path(mem, offsets, data_model, "Players").ok()?;
    let children = datamodel::read_children(mem, offsets, players_addr).ok()?;
    for child in children {
        let Ok(class) = datamodel::read_class(mem, offsets, child) else {
            continue;
        };
        if class != "Player" {
            continue;
        }
        let Ok(name) = datamodel::read_name(mem, offsets, child) else {
            continue;
        };
        if let Ok(GetResult::Supported { value, .. }) = props::get(
            mem,
            offsets,
            data_model,
            &format!("Players.{name}"),
            "Character",
        ) {
            if value
                .get("path")
                .and_then(|v| v.as_str())
                .filter(|s| !s.is_empty())
                .is_some()
            {
                return Some(name);
            }
        }
        let hrp = format!("Workspace.{name}.HumanoidRootPart");
        if datamodel::resolve_path(mem, offsets, data_model, &hrp).is_ok() {
            return Some(name);
        }
    }
    None
}

/// Snapshot live world geometry directly from memory and plan a route.
pub fn plan_live<R: MemReader>(
    mem: &R,
    offsets: &Offsets,
    data_model: u64,
    req: &LivePlanRequest,
) -> Result<PlanResult> {
    let mut tracker = MotionTracker::new();
    plan_live_tracked(mem, offsets, data_model, req, &mut tracker)
}

/// Snapshot live world geometry using a persistent [`MotionTracker`] so
/// moving obstacles and platforms have accurate linear velocity estimates.
pub fn plan_live_tracked<R: MemReader>(
    mem: &R,
    offsets: &Offsets,
    data_model: u64,
    req: &LivePlanRequest,
    tracker: &mut MotionTracker,
) -> Result<PlanResult> {
    let player_name = req
        .player_name
        .clone()
        .or_else(|| resolve_local_player_name(mem, offsets, data_model));
    let char_path = resolve_character_path(mem, offsets, data_model, player_name.as_deref());

    let start = match req.start {
        Some(s) => s,
        None => {
            let Some(ref cpath) = char_path else {
                return Err(Error::BadArguments {
                    message: "could not resolve local player (pass start or player_name)".into(),
                });
            };
            read_vec3_prop(
                mem,
                offsets,
                data_model,
                &format!("{cpath}.HumanoidRootPart"),
                "Position",
            )?
        }
    };

    let goal = match (&req.goal, &req.target) {
        (Some(g), _) => *g,
        (None, Some(target)) => read_vec3_prop(mem, offsets, data_model, target, "Position")?,
        (None, None) => {
            return Err(Error::BadArguments {
                message: "plan_path requires either 'goal' or 'target'".into(),
            });
        }
    };

    let collider_group = req
        .collider_group
        .or_else(|| {
            let cpath = char_path.as_deref()?;
            match props::get(
                mem,
                offsets,
                data_model,
                &format!("{cpath}.HumanoidRootPart"),
                "CollisionGroupId",
            ) {
                Ok(GetResult::Supported { value, .. }) => value.as_u64().map(|v| v as u8),
                _ => None,
            }
        })
        .unwrap_or(0);

    let exclude = req
        .exclude
        .clone()
        .unwrap_or_else(|| char_path.clone().into_iter().collect());

    let dist_h = (goal.x - start.x).hypot(goal.z - start.z);
    let (center, radius) = match req.options.max_window {
        Some(win) if dist_h > win * 0.75 => {
            let (wc, _, _) = sliding_window_bounds(start, goal, win);
            (wc, win + 35.0)
        }
        _ => {
            let c = Vec3 {
                x: 0.5 * (start.x + goal.x),
                y: 0.5 * (start.y + goal.y),
                z: 0.5 * (start.z + goal.z),
            };
            let pad = req
                .options
                .bounds_pad
                .max((dist_h * 0.35).clamp(32.0, 120.0));
            let mut r = req.radius.max(0.5 * dist_h + pad + 20.0);
            if (goal.y - start.y).abs() > req.options.jump_height {
                r = r.max(280.0);
            }
            (c, r)
        }
    };

    let query = PartsQuery {
        root_path: None,
        center: Some(center),
        radius: Some(radius),
        max_parts: world::DEFAULT_MAX_PARTS,
        exclude_prefixes: exclude,
        only_collidable: true,
        collider_group: Some(collider_group),
        include_hulls: req.include_hulls,
    };

    let cg_table = world::read_collision_groups(mem, offsets, data_model).ok();
    let mut parts = world::collect_parts(mem, offsets, data_model, &query)?;
    tracker.update(&mut parts, Instant::now());

    // On a cold tracker with dynamic_window_ms > 0, take a second snapshot to seed velocities.
    if req.dynamic_window_ms > 0 && parts.iter().all(|p| p.velocity.is_none()) {
        std::thread::sleep(Duration::from_millis(req.dynamic_window_ms.min(500)));
        parts = world::collect_parts(mem, offsets, data_model, &query)?;
        tracker.update(&mut parts, Instant::now());
    }

    let voxels = if req.include_terrain {
        world::collect_terrain_voxels(
            mem,
            offsets,
            data_model,
            &TerrainQuery {
                center: Some(center),
                radius: Some(radius),
                ..Default::default()
            },
        )
        .unwrap_or_default()
    } else {
        Vec::new()
    };

    Ok(plan_from_world(
        start,
        goal,
        &parts,
        &voxels,
        Some(collider_group),
        cg_table.as_ref(),
        &req.options,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::world::{CollisionGroupInfo, LocalBox};

    const IDENT: [f64; 9] = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];

    fn make_part(
        path: &str,
        class: &str,
        pos: (f64, f64, f64),
        size: (f64, f64, f64),
    ) -> PartSnapshot {
        PartSnapshot {
            addr: 0,
            path: path.into(),
            class: class.into(),
            position: Vec3 {
                x: pos.0,
                y: pos.1,
                z: pos.2,
            },
            rotation: IDENT,
            size: Vec3 {
                x: size.0,
                y: size.1,
                z: size.2,
            },
            transparency: 0.0,
            anchored: true,
            can_collide: Some(true),
            collision_group_id: Some(0),
            collision_group: Some("Default".into()),
            collision_fidelity: None,
            collision_hulls: None,
            velocity: None,
        }
    }

    #[test]
    fn obb_transforms_and_wedge_slope() {
        let wedge = Obb::from_part(&make_part(
            "W",
            "WedgePart",
            (0.0, 2.0, 0.0),
            (4.0, 4.0, 8.0),
        ));
        assert!((wedge.top_y_at(0.0, -4.0).unwrap() - 0.0).abs() < 1e-5);
        assert!((wedge.top_y_at(0.0, 0.0).unwrap() - 2.0).abs() < 1e-5);
        assert!((wedge.top_y_at(0.0, 4.0).unwrap() - 4.0).abs() < 1e-5);
        assert!(wedge.top_y_at(5.0, 0.0).is_none());
        assert!(!wedge.blocks_capsule(0.0, -3.5, 0.0, 1.5, 2.2, 5.0));
        assert!(wedge.blocks_capsule(0.0, 3.5, 0.0, 1.5, 2.2, 5.0));
    }

    #[test]
    fn grid25d_u_wall_detour_and_debug_png() {
        let parts = vec![
            make_part("Floor", "Part", (0.0, -1.0, 0.0), (80.0, 2.0, 80.0)),
            make_part("WallBack", "Part", (0.0, 4.0, 0.0), (2.0, 8.0, 20.0)),
            make_part("WallTop", "Part", (-6.0, 4.0, -10.0), (14.0, 8.0, 2.0)),
            make_part("WallBot", "Part", (-6.0, 4.0, 10.0), (14.0, 8.0, 2.0)),
        ];
        let tmp = std::env::temp_dir().join("rbxkit_nav_grid_test.png");
        let opts = PlanOptions {
            mode: NavMode::Grid25D,
            cell_size: 2.0,
            debug_png: Some(tmp.clone()),
            ..Default::default()
        };
        let res = plan_from_world(
            Vec3 {
                x: -6.0,
                y: 0.0,
                z: 0.0,
            },
            Vec3 {
                x: 12.0,
                y: 0.0,
                z: 0.0,
            },
            &parts,
            &[],
            None,
            None,
            &opts,
        );
        assert!(res.found);
        assert!(res.waypoints.iter().any(|w| w.z.abs() > 11.0));
        let png = std::fs::read(&tmp).unwrap();
        assert!(png.starts_with(b"\x89PNG\r\n\x1a\n"));
        let _ = std::fs::remove_file(&tmp);
    }

    #[test]
    fn grid25d_arch_precise_tunnel_vs_box_detour() {
        let floor = make_part("Floor", "Part", (0.0, -1.0, 0.0), (80.0, 2.0, 80.0));
        let mut arch_precise = make_part(
            "Arch_Precise",
            "UnionOperation",
            (0.0, 6.0, 0.0),
            (14.0, 12.0, 4.0),
        );
        arch_precise.collision_fidelity = Some("PreciseConvexDecomposition".into());
        arch_precise.collision_hulls = Some(vec![
            LocalBox {
                min: Vec3 {
                    x: -7.0,
                    y: -6.0,
                    z: -2.0,
                },
                max: Vec3 {
                    x: -4.0,
                    y: 6.0,
                    z: 2.0,
                },
                planes: None,
            },
            LocalBox {
                min: Vec3 {
                    x: 4.0,
                    y: -6.0,
                    z: -2.0,
                },
                max: Vec3 {
                    x: 7.0,
                    y: 6.0,
                    z: 2.0,
                },
                planes: None,
            },
            LocalBox {
                min: Vec3 {
                    x: -7.0,
                    y: 2.0,
                    z: -2.0,
                },
                max: Vec3 {
                    x: 7.0,
                    y: 6.0,
                    z: 2.0,
                },
                planes: None,
            },
        ]);
        let opts = PlanOptions {
            mode: NavMode::Grid25D,
            cell_size: 1.0,
            ..Default::default()
        };
        let p_prec = plan_from_world(
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: -10.0,
            },
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 10.0,
            },
            &[floor.clone(), arch_precise],
            &[],
            None,
            None,
            &opts,
        );
        assert!(p_prec.found);
        assert!(p_prec.waypoints.iter().all(|w| w.x.abs() < 2.0));

        let mut arch_box = make_part(
            "Arch_Box",
            "UnionOperation",
            (0.0, 6.0, 0.0),
            (14.0, 12.0, 4.0),
        );
        arch_box.collision_fidelity = Some("Box".into());
        let p_box = plan_from_world(
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: -10.0,
            },
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 10.0,
            },
            &[floor, arch_box],
            &[],
            None,
            None,
            &opts,
        );
        assert!(p_box.found);
        assert!(p_box.waypoints.iter().any(|w| w.x.abs() > 7.5));
    }

    #[test]
    fn grid25d_collision_group_filtering() {
        let floor = make_part("Floor", "Part", (0.0, -1.0, 0.0), (80.0, 2.0, 80.0));
        let mut passable = make_part("PassableWall", "Part", (0.0, 5.0, 0.0), (14.0, 10.0, 2.0));
        passable.collision_group_id = Some(1);
        let mut solid = make_part("SolidWall", "Part", (0.0, 5.0, 0.0), (14.0, 10.0, 2.0));
        solid.collision_group_id = Some(2);

        let cgt = CollisionGroupTable {
            groups: vec![
                CollisionGroupInfo {
                    id: 0,
                    name: "Default".into(),
                    mask: 0xFFFF_FFF5,
                },
                CollisionGroupInfo {
                    id: 1,
                    name: "RbxKitPassable".into(),
                    mask: 0xFFFF_FFFE,
                },
                CollisionGroupInfo {
                    id: 2,
                    name: "RbxKitSolid".into(),
                    mask: 0xFFFF_FFFF,
                },
            ],
        };
        let opts = PlanOptions {
            mode: NavMode::Grid25D,
            cell_size: 2.0,
            ..Default::default()
        };
        let p_pass = plan_from_world(
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: -10.0,
            },
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 10.0,
            },
            &[floor.clone(), passable],
            &[],
            Some(0),
            Some(&cgt),
            &opts,
        );
        assert!(p_pass.found);
        assert!(p_pass.waypoints.iter().all(|w| w.x.abs() < 2.0));

        let p_solid = plan_from_world(
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: -10.0,
            },
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 10.0,
            },
            &[floor, solid],
            &[],
            Some(0),
            Some(&cgt),
            &opts,
        );
        assert!(p_solid.found);
        assert!(p_solid.waypoints.iter().any(|w| w.x.abs() > 7.0));
    }

    #[test]
    fn grid25d_terrain_solid_and_water_swim() {
        let floor = make_part("Floor", "Part", (0.0, -1.0, 0.0), (80.0, 2.0, 80.0));
        let mut voxels = vec![TerrainVoxel {
            x: 0.0,
            y: 2.0,
            z: 0.0,
            material_id: 8,
            material: "Rock".into(),
            occupancy: 1.0,
            water_occupancy: 0.0,
        }];
        // Wide water band spanning across the path so swimming is strictly shorter than detouring.
        for i in -8..=12 {
            voxels.push(TerrainVoxel {
                x: i as f64 * 4.0,
                y: 2.0,
                z: 0.0,
                material_id: 1,
                material: "Water".into(),
                occupancy: 0.0,
                water_occupancy: 1.0,
            });
        }
        let opts = PlanOptions {
            mode: NavMode::Grid25D,
            cell_size: 2.0,
            ..Default::default()
        };
        let res = plan_from_world(
            Vec3 {
                x: 10.0,
                y: 4.0,
                z: -8.0,
            },
            Vec3 {
                x: 10.0,
                y: 4.0,
                z: 8.0,
            },
            &[floor],
            &voxels,
            None,
            None,
            &opts,
        );
        assert!(res.found);
        assert!(res.waypoints.iter().any(|w| w.swim));
    }

    #[test]
    fn surface3d_stacked_bridge_and_truss_ladder_climb() {
        let parts = vec![
            make_part("Ground", "Part", (0.0, -1.0, 0.0), (40.0, 2.0, 40.0)),
            make_part("Upper", "Part", (0.0, 15.0, 8.0), (14.0, 2.0, 14.0)),
            make_part("Truss", "TrussPart", (0.0, 8.0, 0.0), (2.0, 16.0, 2.0)),
        ];
        let opts = PlanOptions {
            mode: NavMode::Auto,
            cell_size: 2.0,
            ..Default::default()
        };
        let res = plan_from_world(
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: -6.0,
            },
            Vec3 {
                x: 0.0,
                y: 16.0,
                z: 8.0,
            },
            &parts,
            &[],
            None,
            None,
            &opts,
        );
        assert!(res.found, "expected climb route onto upper platform");
        assert_eq!(res.mode, "surface3d");
        assert!(res.waypoints.iter().any(|w| w.climb));
        assert!(res.waypoints.last().unwrap().y >= 15.0);
    }

    #[test]
    fn grid25d_swept_moving_obstacle_avoids_predicted_path() {
        let floor = make_part("Floor", "Part", (0.0, -1.0, 0.0), (80.0, 2.0, 80.0));
        let mut obs = make_part("MovingObs", "Part", (-4.0, 3.0, 0.0), (4.0, 6.0, 4.0));
        obs.velocity = Some(Vec3 {
            x: 12.0,
            y: 0.0,
            z: 0.0,
        }); // sweeps x=-4..+5 over 0.75s

        let opts = PlanOptions {
            mode: NavMode::Grid25D,
            cell_size: 1.0,
            predict_horizon_s: 0.75,
            ..Default::default()
        };
        let res = plan_from_world(
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: -10.0,
            },
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 10.0,
            },
            &[floor, obs],
            &[],
            None,
            None,
            &opts,
        );
        assert!(res.found);
        assert_eq!(res.moving_parts_count, 1);
        // Must detour around the predicted sweep across x=0 instead of walking straight through.
        let max_abs_x = res
            .waypoints
            .iter()
            .map(|w| w.x.abs())
            .fold(0.0_f64, f64::max);
        assert!(
            max_abs_x > 3.5,
            "expected detour around sweep, max_abs_x={max_abs_x}"
        );
    }

    #[test]
    fn surface3d_moving_platform_tags_platform_waypoints() {
        let start_ledge = make_part(
            "Workspace.StartLedge",
            "Part",
            (60.0, 4.5, 42.0),
            (8.0, 1.0, 10.0),
        );
        let end_ledge = make_part(
            "Workspace.EndLedge",
            "Part",
            (88.0, 4.5, 42.0),
            (8.0, 1.0, 10.0),
        );
        let mut plat = make_part(
            "Workspace.MovingPlatform",
            "Part",
            (74.0, 4.5, 42.0),
            (8.0, 1.0, 10.0),
        );
        plat.velocity = Some(Vec3 {
            x: 6.0,
            y: 0.0,
            z: 0.0,
        });

        let opts = PlanOptions {
            mode: NavMode::Auto,
            cell_size: 2.0,
            ..Default::default()
        };
        let res = plan_from_world(
            Vec3 {
                x: 60.0,
                y: 5.0,
                z: 42.0,
            },
            Vec3 {
                x: 88.0,
                y: 5.0,
                z: 42.0,
            },
            &[start_ledge, plat, end_ledge],
            &[],
            None,
            None,
            &opts,
        );
        assert!(res.found, "expected route across moving platform");
        assert_eq!(res.mode, "surface3d");
        assert_eq!(res.moving_parts_count, 1);
        assert!(
            res.waypoints
                .iter()
                .any(|w| w.platform.as_deref() == Some("Workspace.MovingPlatform")),
            "expected platform-tagged waypoint: {:?}",
            res.waypoints
        );
    }

    #[test]
    fn plan_from_world_avoids_runtime_blocked_points() {
        let floor = make_part(
            "Workspace.Floor",
            "Part",
            (0.0, -0.5, 0.0),
            (50.0, 1.0, 40.0),
        );
        let start = Vec3 {
            x: -12.0,
            y: 0.0,
            z: 0.0,
        };
        let goal = Vec3 {
            x: 12.0,
            y: 0.0,
            z: 0.0,
        };
        let opts = PlanOptions {
            mode: NavMode::NavMesh3D,
            cell_size: 1.5,
            blocked_points: vec![Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            }],
            ..PlanOptions::default()
        };
        let res = plan_from_world(start, goal, &[floor], &[], Some(0), None, &opts);
        assert!(res.found, "should detour around blocked point");
        // Verify no segment passes directly through the blocked box center (0, 0).
        for pair in res.waypoints.windows(2) {
            let (a, b) = (&pair[0], &pair[1]);
            for k in 0..=12 {
                let t = k as f64 / 12.0;
                let mx = a.x + (b.x - a.x) * t;
                let mz = a.z + (b.z - a.z) * t;
                assert!(
                    mx.hypot(mz) > 1.8,
                    "path went through runtime blocked point near ({mx:.2}, {mz:.2})"
                );
            }
        }
    }

    #[test]
    fn convex_hull_ramp_walkable_and_empty_corner_passable() {
        let floor = make_part(
            "Workspace.Floor",
            "Part",
            (0.0, -0.5, 0.0),
            (60.0, 1.0, 20.0),
        );
        // MeshPart triangular-prism ramp spanning x in [-6, 6], y in [0, 6], z in [-4, 4].
        // Centered at (0, 3, 0): slope plane runs from (-6, 0) to (6, 6) in world XY,
        // i.e. local (-6, -3) to (6, 3) => -x + 2y <= 0 => normalized (-1/sqrt(5), 2/sqrt(5), 0, 0).
        let inv = 1.0 / 5.0f64.sqrt();
        let mut ramp = make_part(
            "Workspace.HullRamp",
            "MeshPart",
            (0.0, 3.0, 0.0),
            (12.0, 6.0, 8.0),
        );
        ramp.collision_hulls = Some(vec![LocalBox {
            min: Vec3 {
                x: -6.0,
                y: -3.0,
                z: -4.0,
            },
            max: Vec3 {
                x: 6.0,
                y: 3.0,
                z: 4.0,
            },
            planes: Some(vec![[-inv, 2.0 * inv, 0.0, 0.0]]),
        }]);
        let platform = make_part("Workspace.Top", "Part", (10.0, 5.5, 0.0), (8.0, 1.0, 8.0));

        let obb = Obb::from_part_hulls(&ramp).into_iter().next().unwrap();
        // Exact sloped heights (not flat y = 6.0).
        let y_lo = obb.top_y_at(-4.0, 0.0).expect("hit low ramp");
        let y_mid = obb.top_y_at(0.0, 0.0).expect("hit mid ramp");
        let y_hi = obb.top_y_at(4.0, 0.0).expect("hit high ramp");
        assert!((y_lo - 1.0).abs() < 1e-4, "y_lo={y_lo}");
        assert!((y_mid - 3.0).abs() < 1e-4, "y_mid={y_mid}");
        assert!((y_hi - 5.0).abs() < 1e-4, "y_hi={y_hi}");

        // Empty air above the low end (inside the AABB!) must not block a capsule.
        // Slope normal is (-1/sqrt(5), 2/sqrt(5), 0); at step_height=1.5 above foot_y=1.0
        // the perpendicular clearance is 1.5 * 2/sqrt(5) = 1.34 > radius (1.0).
        assert!(!obb.blocks_capsule(-4.0, 0.0, 1.0, 1.0, 1.5, 5.0));
        // Inside the solid lower half must block.
        assert!(obb.blocks_capsule(4.0, 0.0, 0.0, 1.0, 1.0, 4.0));

        // VoxelNavMesh3D must walk smoothly up the convex hull ramp to the top platform.
        let opts = PlanOptions {
            mode: NavMode::NavMesh3D,
            cell_size: 1.5,
            ..PlanOptions::default()
        };
        let res = plan_from_world(
            Vec3 {
                x: -12.0,
                y: 0.0,
                z: 0.0,
            },
            Vec3 {
                x: 10.0,
                y: 6.0,
                z: 0.0,
            },
            &[floor, ramp, platform],
            &[],
            Some(0),
            None,
            &opts,
        );
        assert!(res.found, "should walk up convex hull ramp");
        assert!(
            res.waypoints
                .iter()
                .any(|w| w.y > 1.5 && w.y < 5.0 && w.x > -6.0 && w.x < 6.0),
            "expected intermediate slope waypoints: {:?}",
            res.waypoints
        );
    }

    #[test]
    fn navmesh3d_auto_expands_window_to_find_distant_bridge() {
        // Player at (0, 0, 0) directly beneath elevated tower top (0, 26, 0).
        // No local ramp within 60 studs; a long bridge slopes from z=160 (y=0) up to z=0 (y=26).
        let mut parts = vec![
            make_part(
                "Workspace.Ground",
                "Part",
                (0.0, -0.5, 80.0),
                (80.0, 1.0, 220.0),
            ),
            make_part(
                "Workspace.TowerTop",
                "Part",
                (0.0, 25.5, 0.0),
                (14.0, 1.0, 14.0),
            ),
        ];
        let steps = 16;
        for i in 0..=steps {
            let t = i as f64 / steps as f64;
            let z = 160.0 - t * 152.0; // 160 -> 8
            let top_y = t * 26.0;
            let h = 2.0;
            parts.push(make_part(
                &format!("Workspace.BridgeStep{i}"),
                "Part",
                (0.0, top_y - h * 0.5, z),
                (10.0, h, 14.0),
            ));
        }

        let opts = PlanOptions {
            mode: NavMode::NavMesh3D,
            cell_size: 2.0,
            bounds_pad: 24.0,
            allow_partial: true,
            ..PlanOptions::default()
        };
        let res = plan_from_world(
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            Vec3 {
                x: 0.0,
                y: 26.0,
                z: 0.0,
            },
            &parts,
            &[],
            Some(0),
            None,
            &opts,
        );
        assert!(
            res.found,
            "should find bridge route via auto-expanded window"
        );
        assert!(
            !res.partial,
            "expected exact bridge route, not partial frontier"
        );
        assert!(
            res.waypoints.iter().any(|w| w.z > 120.0),
            "expected route to go out to distant bridge entrance near z=160: {:?}",
            res.waypoints
        );
        assert!(
            (res.waypoints.last().unwrap().y - 26.0).abs() < 1.5,
            "expected route to reach tower top y=26: {:?}",
            res.waypoints
        );
    }
}
