//! Real-time swept-capsule kinematic character physics & MPC rollout predictor.
//!
//! Uses a lightweight Roblox-tuned Humanoid physics model (`WalkSpeed = 16`,
//! `JumpPower = 50`, `Gravity = 196.2`, `step_height = 2.2`, wall sliding, and
//! moving-platform carry) to roll out candidate camera-relative `WASD + Space`
//! inputs 0.5–1.0s ahead in < 1ms before sending any OS input.

use std::time::Instant;

use serde::Serialize;

use crate::nav::Obb;
use crate::project::Vec3;
use crate::world::TerrainVoxel;

/// One obstacle or platform with optional linear velocity for future-time queries.
#[derive(Debug, Clone)]
pub struct MovingObb {
    pub obb: Obb,
    pub vel: Vec3,
    pub is_platform: bool,
}

impl MovingObb {
    pub fn at_time(&self, t: f64) -> Obb {
        if t == 0.0 || (self.vel.x == 0.0 && self.vel.y == 0.0 && self.vel.z == 0.0) {
            return self.obb.clone();
        }
        let mut out = self.obb.clone();
        let dx = self.vel.x * t;
        let dy = self.vel.y * t;
        let dz = self.vel.z * t;
        out.cx += dx;
        out.cy += dy;
        out.cz += dz;
        out.aabb_min_x += dx;
        out.aabb_max_x += dx;
        out.aabb_min_y += dy;
        out.aabb_max_y += dy;
        out.aabb_min_z += dz;
        out.aabb_max_z += dz;
        out
    }
}

/// Spatially bucketed snapshot of solid geometry + water surfaces for fast MPC rollouts.
#[derive(Debug, Clone)]
pub struct PhysicsWorld {
    origin_x: f64,
    origin_z: f64,
    bucket_size: f64,
    nx: usize,
    nz: usize,
    buckets: Vec<Vec<usize>>,
    obbs: Vec<MovingObb>,
    water_buckets: Vec<Vec<(f64, f64, f64)>>, // (x, z, surface_y)
}

impl PhysicsWorld {
    pub fn build(
        obbs: Vec<Obb>,
        water_voxels: &[&TerrainVoxel],
        center: Vec3,
        radius: f64,
    ) -> Self {
        let bucket_size = 8.0;
        let min_x = center.x - radius;
        let min_z = center.z - radius;
        let nx = (((radius * 2.0) / bucket_size).ceil() as usize).max(1);
        let nz = (((radius * 2.0) / bucket_size).ceil() as usize).max(1);

        let moving: Vec<MovingObb> = obbs
            .into_iter()
            .filter(|o| !o.is_swept_ghost)
            .map(|o| {
                let vel = o.velocity.unwrap_or(Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                });
                let is_platform =
                    o.rot[4] > 0.9 && o.hx * 2.0 >= 3.0 && o.hz * 2.0 >= 3.0 && o.hy * 2.0 <= 3.5;
                MovingObb {
                    obb: o,
                    vel,
                    is_platform,
                }
            })
            .collect();

        let mut buckets: Vec<Vec<usize>> = vec![Vec::new(); nx * nz];
        for (i, mo) in moving.iter().enumerate() {
            // Expand bucket insertion along expected ~1.0s velocity so future queries hit.
            let pad = 2.0;
            let x_lo = mo.obb.aabb_min_x.min(mo.obb.aabb_min_x + mo.vel.x) - pad;
            let x_hi = mo.obb.aabb_max_x.max(mo.obb.aabb_max_x + mo.vel.x) + pad;
            let z_lo = mo.obb.aabb_min_z.min(mo.obb.aabb_min_z + mo.vel.z) - pad;
            let z_hi = mo.obb.aabb_max_z.max(mo.obb.aabb_max_z + mo.vel.z) + pad;

            let ix0 = (((x_lo - min_x) / bucket_size).floor() as isize).clamp(0, nx as isize - 1)
                as usize;
            let ix1 = (((x_hi - min_x) / bucket_size).floor() as isize).clamp(0, nx as isize - 1)
                as usize;
            let iz0 = (((z_lo - min_z) / bucket_size).floor() as isize).clamp(0, nz as isize - 1)
                as usize;
            let iz1 = (((z_hi - min_z) / bucket_size).floor() as isize).clamp(0, nz as isize - 1)
                as usize;
            for iz in iz0..=iz1 {
                let row = iz * nx;
                for ix in ix0..=ix1 {
                    buckets[row + ix].push(i);
                }
            }
        }

        let mut water_buckets: Vec<Vec<(f64, f64, f64)>> = vec![Vec::new(); nx * nz];
        for wv in water_voxels {
            let surf_y = (wv.y - 2.0) + 4.0 * f64::from(wv.water_occupancy.clamp(0.0, 1.0));
            let ix0 = (((wv.x - 2.1 - min_x) / bucket_size).floor() as isize)
                .clamp(0, nx as isize - 1) as usize;
            let ix1 = (((wv.x + 2.1 - min_x) / bucket_size).floor() as isize)
                .clamp(0, nx as isize - 1) as usize;
            let iz0 = (((wv.z - 2.1 - min_z) / bucket_size).floor() as isize)
                .clamp(0, nz as isize - 1) as usize;
            let iz1 = (((wv.z + 2.1 - min_z) / bucket_size).floor() as isize)
                .clamp(0, nz as isize - 1) as usize;
            for iz in iz0..=iz1 {
                let row = iz * nx;
                for ix in ix0..=ix1 {
                    water_buckets[row + ix].push((wv.x, wv.z, surf_y));
                }
            }
        }

        Self {
            origin_x: min_x,
            origin_z: min_z,
            bucket_size,
            nx,
            nz,
            buckets,
            obbs: moving,
            water_buckets,
        }
    }

    pub fn part_count(&self) -> usize {
        self.obbs.len()
    }

    fn bucket_idx(&self, x: f64, z: f64) -> usize {
        let ix = (((x - self.origin_x) / self.bucket_size).floor() as isize)
            .clamp(0, self.nx as isize - 1) as usize;
        let iz = (((z - self.origin_z) / self.bucket_size).floor() as isize)
            .clamp(0, self.nz as isize - 1) as usize;
        iz * self.nx + ix
    }

    fn bucket_at(&self, x: f64, z: f64) -> &[usize] {
        &self.buckets[self.bucket_idx(x, z)]
    }

    pub fn water_surface_at(&self, x: f64, z: f64) -> Option<f64> {
        let mut best: Option<f64> = None;
        for &(wx, wz, sy) in &self.water_buckets[self.bucket_idx(x, z)] {
            if (x - wx).abs() <= 2.1 && (z - wz).abs() <= 2.1 {
                best = Some(best.map(|b| b.max(sy)).unwrap_or(sy));
            }
        }
        best
    }

    pub fn ground_y_near(
        &self,
        x: f64,
        z: f64,
        approx_foot_y: f64,
        max_above: f64,
        max_below: f64,
    ) -> Option<(f64, usize)> {
        let mut best: Option<(f64, usize)> = None;
        let lo = approx_foot_y - max_below;
        let hi = approx_foot_y + max_above;
        for &idx in self.bucket_at(x, z) {
            let obb = self.obbs[idx].at_time(0.0);
            if let Some(ty) = obb.top_y_at(x, z) {
                if ty >= lo && ty <= hi && best.map(|b| ty > b.0).unwrap_or(true) {
                    best = Some((ty, idx));
                }
            }
        }
        best
    }
}

/// Roblox-tuned kinematic character constants.
#[derive(Debug, Clone)]
pub struct CharacterPhysics {
    pub walk_speed: f64,
    pub jump_power: f64,
    pub gravity: f64,
    pub capsule_radius: f64,
    pub capsule_height: f64,
    pub step_height: f64,
    pub dt: f64,
}

impl Default for CharacterPhysics {
    fn default() -> Self {
        Self {
            walk_speed: 16.0,
            jump_power: 50.0,
            gravity: 196.2,
            capsule_radius: 1.05,
            capsule_height: 5.0,
            step_height: 2.2,
            dt: 1.0 / 30.0,
        }
    }
}

/// Simulated character kinematic state (`pos` is **feet** world Y).
#[derive(Debug, Clone)]
pub struct SimState {
    pub pos: Vec3,
    pub vel: Vec3,
    pub grounded: bool,
    pub in_water: bool,
    pub standing_on: Option<usize>,
}

impl SimState {
    pub fn from_hrp(hrp_pos: Vec3, vel: Vec3) -> Self {
        Self {
            pos: Vec3 {
                x: hrp_pos.x,
                y: hrp_pos.y - 3.0, // Approximate R15 HumanoidRootPart center -> feet.
                z: hrp_pos.z,
            },
            vel,
            grounded: true,
            in_water: false,
            standing_on: None,
        }
    }

    pub fn from_hrp_in_world(
        hrp_pos: Vec3,
        vel: Vec3,
        foot_offset: f64,
        world: &PhysicsWorld,
    ) -> Self {
        let foot_y = hrp_pos.y - foot_offset;
        let in_water = world
            .water_surface_at(hrp_pos.x, hrp_pos.z)
            .is_some_and(|sy| foot_y <= sy + 0.5);
        let support = world.ground_y_near(hrp_pos.x, hrp_pos.z, foot_y, 1.0, 0.85);
        let (grounded, standing_on, resolved_y) = if vel.y > 2.0 {
            (false, None, foot_y)
        } else if let Some((gy, idx)) = support {
            (true, Some(idx), gy)
        } else {
            (false, None, foot_y)
        };
        Self {
            pos: Vec3 {
                x: hrp_pos.x,
                y: resolved_y,
                z: hrp_pos.z,
            },
            vel,
            grounded,
            in_water,
            standing_on,
        }
    }
}

/// Advance the character by one `cfg.dt` step under `move_dir_xz` (unit or zero).
/// Returns `(hit_wall, drop_amount)`.
pub fn step_character(
    state: &mut SimState,
    move_dir_xz: (f64, f64),
    jump: bool,
    world: &PhysicsWorld,
    t: f64,
    cfg: &CharacterPhysics,
) -> (bool, f64) {
    let dt = cfg.dt;
    let start_y = state.pos.y;

    // Inherit moving platform velocity if standing on one.
    if state.grounded {
        if let Some(idx) = state.standing_on {
            let mo = &world.obbs[idx];
            if mo.is_platform {
                state.pos.x += mo.vel.x * dt;
                state.pos.z += mo.vel.z * dt;
            }
        }
    }

    // Horizontal velocity command.
    let speed = if state.in_water {
        cfg.walk_speed * 0.85
    } else {
        cfg.walk_speed
    };
    let vx = move_dir_xz.0 * speed;
    let vz = move_dir_xz.1 * speed;
    state.vel.x = vx;
    state.vel.z = vz;

    // Jump impulse.
    if jump && (state.grounded || state.in_water) {
        state.vel.y = if state.in_water {
            cfg.jump_power * 0.72
        } else {
            cfg.jump_power
        };
        state.grounded = false;
        state.standing_on = None;
    }

    // Vertical gravity.
    if state.in_water && !jump {
        state.vel.y = (state.vel.y - cfg.gravity * 0.15 * dt).max(-4.0);
    } else {
        state.vel.y -= cfg.gravity * dt;
    }

    // Horizontal swept check with simple axis wall-sliding.
    let mut hit_wall = false;
    let dx = state.vel.x * dt;
    let dz = state.vel.z * dt;
    let cand_x = state.pos.x + dx;
    let cand_z = state.pos.z + dz;

    let blocked_at = |x: f64, z: f64, y: f64| -> bool {
        world.bucket_at(x, z).iter().any(|&idx| {
            let obb = world.obbs[idx].at_time(t);
            obb.blocks_capsule(
                x,
                z,
                y,
                cfg.capsule_radius,
                cfg.step_height,
                cfg.capsule_height,
            )
        })
    };

    if !blocked_at(cand_x, cand_z, state.pos.y) {
        state.pos.x = cand_x;
        state.pos.z = cand_z;
    } else {
        // First try stepping up onto a slope/stair surface within step_height.
        let mut step_y: Option<f64> = None;
        for &idx in world.bucket_at(cand_x, cand_z) {
            let obb = world.obbs[idx].at_time(t);
            if let Some(ty) = obb.top_y_at(cand_x, cand_z) {
                if ty > state.pos.y
                    && ty <= state.pos.y + cfg.step_height
                    && step_y.map(|sy| ty < sy).unwrap_or(true)
                    && !blocked_at(cand_x, cand_z, ty)
                {
                    step_y = Some(ty);
                }
            }
        }
        if let Some(ty) = step_y {
            state.pos.x = cand_x;
            state.pos.z = cand_z;
            state.pos.y = ty;
        } else {
            hit_wall = true;
            // Slide along X/Z axes or rotated tangent directions to avoid sticking on diagonal walls.
            let mut best_slide: Option<(f64, f64, f64)> = None;
            let try_slide = |nx: f64, nz: f64, best: &mut Option<(f64, f64, f64)>| {
                let sdx = nx - state.pos.x;
                let sdz = nz - state.pos.z;
                let prog = sdx * dx + sdz * dz;
                if prog > 1e-6
                    && !blocked_at(nx, nz, state.pos.y)
                    && best.map(|b| prog > b.0).unwrap_or(true)
                {
                    *best = Some((prog, nx, nz));
                }
            };
            if dx.abs() > 1e-5 {
                try_slide(cand_x, state.pos.z, &mut best_slide);
            }
            if dz.abs() > 1e-5 {
                try_slide(state.pos.x, cand_z, &mut best_slide);
            }
            if dx.hypot(dz) > 1e-5 {
                for deg in [45.0_f64, -45.0_f64, 70.0_f64, -70.0_f64] {
                    let ang = deg.to_radians();
                    let (sa, ca) = ang.sin_cos();
                    let rdx = (dx * ca - dz * sa) * 0.75;
                    let rdz = (dx * sa + dz * ca) * 0.75;
                    try_slide(state.pos.x + rdx, state.pos.z + rdz, &mut best_slide);
                }
            }
            if let Some((_, nx, nz)) = best_slide {
                state.pos.x = nx;
                state.pos.z = nz;
            }
        }
    }

    // Vertical integration & ground/platform support.
    let next_y = state.pos.y + state.vel.y * dt;
    let mut best_ground: Option<(f64, usize)> = None;
    for &idx in world.bucket_at(state.pos.x, state.pos.z) {
        let obb = world.obbs[idx].at_time(t);
        if let Some(ty) = obb.top_y_at(state.pos.x, state.pos.z) {
            if ty <= state.pos.y + cfg.step_height
                && ty >= next_y - 0.6
                && best_ground.map(|g| ty > g.0).unwrap_or(true)
            {
                best_ground = Some((ty, idx));
            }
        }
    }

    if let Some((gy, idx)) = best_ground {
        state.pos.y = gy;
        state.vel.y = 0.0;
        state.grounded = true;
        state.standing_on = Some(idx);
    } else {
        state.pos.y = next_y;
        state.grounded = false;
        state.standing_on = None;
    }

    // Water buoyancy check.
    if let Some(ws_y) = world.water_surface_at(state.pos.x, state.pos.z) {
        if state.pos.y <= ws_y {
            state.in_water = true;
            if state.pos.y < ws_y - 1.5 {
                state.pos.y = ws_y - 1.5;
                if state.vel.y < 0.0 {
                    state.vel.y = 0.0;
                }
            }
        } else {
            state.in_water = false;
        }
    } else {
        state.in_water = false;
    }

    let drop = (start_y - state.pos.y).max(0.0);
    (hit_wall, drop)
}

/// Output returned by [`choose_best_action`] (serialized to JSON for Python).
#[derive(Debug, Clone, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct MpcDecision {
    pub keys: Vec<String>,
    pub jump: bool,
    pub predicted_end: Vec3,
    pub hit_wall: bool,
    pub fell_off: bool,
    pub avoided_hazard: bool,
    pub score: f64,
    pub duration_ms: f64,
    pub parts_count: usize,
}

fn camera_basis_xz(cam_rot: [f64; 9]) -> ((f64, f64), (f64, f64)) {
    let mut fx = -cam_rot[2];
    let mut fz = -cam_rot[8];
    let flen = fx.hypot(fz);
    if flen < 1e-4 {
        fx = -cam_rot[5];
        fz = -cam_rot[3];
    }
    let flen = fx.hypot(fz).max(1e-6);
    fx /= flen;
    fz /= flen;

    let mut rx = cam_rot[0];
    let mut rz = cam_rot[6];
    let rlen = rx.hypot(rz);
    if rlen < 1e-6 {
        rx = -fz;
        rz = fx;
    } else {
        rx /= rlen;
        rz /= rlen;
    }
    ((fx, fz), (rx, rz))
}

/// Roll out candidate camera-relative `WASD` × `{jump=false, jump=true}` actions
/// over `horizon_s` seconds and pick the highest-scoring safe move.
pub fn choose_best_action(
    initial: &SimState,
    waypoint: Vec3,
    cam_rot: [f64; 9],
    world: &PhysicsWorld,
    cfg: &CharacterPhysics,
    horizon_s: f64,
) -> MpcDecision {
    let t0 = Instant::now();
    let steps = ((horizon_s.clamp(0.15, 1.5)) / cfg.dt).round() as usize;
    let ((fx, fz), (rx, rz)) = camera_basis_xz(cam_rot);

    let init_dist = (waypoint.x - initial.pos.x).hypot(waypoint.z - initial.pos.z);
    let waypoint_on_land = world.water_surface_at(waypoint.x, waypoint.z).is_none();

    const CANDIDATES: [(&[&str], f64, f64); 9] = [
        (&["W"], 1.0, 0.0),
        (&["W", "D"], 1.0, 1.0),
        (&["D"], 0.0, 1.0),
        (&["S", "D"], -1.0, 1.0),
        (&["S"], -1.0, 0.0),
        (&["S", "A"], -1.0, -1.0),
        (&["A"], 0.0, -1.0),
        (&["W", "A"], 1.0, -1.0),
        (&[], 0.0, 0.0),
    ];

    let dx_w = waypoint.x - initial.pos.x;
    let dz_w = waypoint.z - initial.pos.z;
    let mut naive_idx = 0usize;
    let mut best_align = f64::NEG_INFINITY;
    for (ci, &(_k, fwd, rgt)) in CANDIDATES.iter().enumerate() {
        let mx = fx * fwd + rx * rgt;
        let mz = fz * fwd + rz * rgt;
        let mlen = mx.hypot(mz);
        if mlen > 1e-6 {
            let align = (mx / mlen) * dx_w + (mz / mlen) * dz_w;
            if align > best_align {
                best_align = align;
                naive_idx = ci;
            }
        }
    }

    let mut naive_keys: Vec<String> = Vec::new();
    let mut naive_hazardous = false;
    let mut best: Option<(MpcDecision, bool)> = None;
    for (ci, &(keys, fwd, rgt)) in CANDIDATES.iter().enumerate() {
        let mx = fx * fwd + rx * rgt;
        let mz = fz * fwd + rz * rgt;
        let mlen = mx.hypot(mz);
        let dir = if mlen > 1e-6 {
            (mx / mlen, mz / mlen)
        } else {
            (0.0, 0.0)
        };

        for jump in [false, true] {
            let mut sim = initial.clone();
            let mut any_wall = false;
            let mut total_drop = 0.0;
            let mut entered_water = false;

            let mut min_dist = init_dist;
            for s in 0..steps {
                let t = (s as f64) * cfg.dt;
                let (hw, dr) = step_character(&mut sim, dir, jump && s == 0, world, t, cfg);
                if hw {
                    any_wall = true;
                }
                total_drop += dr;
                if sim.in_water && !initial.in_water {
                    entered_water = true;
                }
                let sd = (waypoint.x - sim.pos.x).hypot(waypoint.z - sim.pos.z);
                if sd < min_dist {
                    min_dist = sd;
                }
            }

            let end_dist = (waypoint.x - sim.pos.x).hypot(waypoint.z - sim.pos.z);
            let best_progress = init_dist - min_dist;
            let end_progress = (init_dist - end_dist).max(0.0);
            let mut score = best_progress * 2.5 + end_progress * 0.5;

            let fell_off = total_drop > 6.0 && (waypoint.y - initial.pos.y) >= -3.0;
            if ci == naive_idx && !jump {
                naive_keys = keys.iter().map(|s| (*s).to_string()).collect();
                naive_hazardous = any_wall || fell_off || (entered_water && waypoint_on_land);
            }
            if any_wall {
                score -= 5.0;
            }
            if fell_off {
                score -= 28.0;
            }
            if entered_water && waypoint_on_land {
                score -= 22.0;
            }
            if jump {
                score -= 0.85;
            }
            // Strongly prefer moving over freezing in place when not yet at waypoint.
            if keys.is_empty() && init_dist > 1.5 {
                score -= 4.0;
            }

            let cand = MpcDecision {
                keys: keys.iter().map(|s| (*s).to_string()).collect(),
                jump,
                predicted_end: sim.pos,
                hit_wall: any_wall,
                fell_off,
                avoided_hazard: false,
                score,
                duration_ms: t0.elapsed().as_secs_f64() * 1000.0,
                parts_count: world.part_count(),
            };

            if best
                .as_ref()
                .map(|(b, _)| cand.score > b.score)
                .unwrap_or(true)
            {
                best = Some((cand, entered_water));
            }
        }
    }

    let (mut out, best_entered_water) = best.expect("at least one candidate");
    out.avoided_hazard = naive_hazardous
        && !out.fell_off
        && !(best_entered_water && waypoint_on_land)
        && (out.keys != naive_keys || out.jump);
    out.duration_ms = t0.elapsed().as_secs_f64() * 1000.0;
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ident() -> [f64; 9] {
        [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    }

    #[test]
    fn mpc_jumps_over_low_fence_instead_of_slamming_into_it() {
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
                z: 60.0,
            },
            "Part".into(),
            "Floor".into(),
        );
        // 4.1-stud fence at z = -4 directly between player (0,0,0) and goal (0,0,-14).
        let fence = Obb::new(
            Vec3 {
                x: 0.0,
                y: 2.05,
                z: -4.0,
            },
            ident(),
            Vec3 {
                x: 24.0,
                y: 4.1,
                z: 0.7,
            },
            "Part".into(),
            "Fence".into(),
        );
        let world = PhysicsWorld::build(
            vec![floor, fence],
            &[],
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            40.0,
        );
        let cfg = CharacterPhysics::default();
        let init = SimState {
            pos: Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            vel: Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            grounded: true,
            in_water: false,
            standing_on: Some(0),
        };
        let decision = choose_best_action(
            &init,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: -14.0,
            },
            ident(),
            &world,
            &cfg,
            0.7,
        );
        assert!(
            decision.jump,
            "MPC should jump over the 4.1-stud fence, got {:?}",
            decision
        );
        assert!(
            decision.predicted_end.z < -6.0,
            "should clear past the fence"
        );
    }

    #[test]
    fn mpc_stays_centered_on_narrow_elevated_bridge() {
        let bridge = Obb::new(
            Vec3 {
                x: 0.0,
                y: 13.5,
                z: -10.0,
            },
            ident(),
            Vec3 {
                x: 4.0,
                y: 1.0,
                z: 30.0,
            },
            "Part".into(),
            "NarrowBridge".into(),
        );
        let world = PhysicsWorld::build(
            vec![bridge],
            &[],
            Vec3 {
                x: 0.0,
                y: 14.0,
                z: 0.0,
            },
            40.0,
        );
        let cfg = CharacterPhysics::default();
        let init = SimState {
            pos: Vec3 {
                x: 0.0,
                y: 14.0,
                z: 0.0,
            },
            vel: Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            grounded: true,
            in_water: false,
            standing_on: Some(0),
        };
        // Goal slightly off to the right side of the narrow bridge.
        let decision = choose_best_action(
            &init,
            Vec3 {
                x: 6.0,
                y: 14.0,
                z: -14.0,
            },
            ident(),
            &world,
            &cfg,
            0.65,
        );
        assert!(
            !decision.fell_off,
            "MPC must not walk off the elevated bridge"
        );
        assert!(decision.predicted_end.y >= 13.5);
    }

    #[test]
    fn moving_platform_carries_grounded_character() {
        let mut plat = Obb::new(
            Vec3 {
                x: 0.0,
                y: -0.5,
                z: 0.0,
            },
            ident(),
            Vec3 {
                x: 10.0,
                y: 1.0,
                z: 10.0,
            },
            "Part".into(),
            "MovingPlat".into(),
        );
        plat.velocity = Some(Vec3 {
            x: 10.0,
            y: 0.0,
            z: 0.0,
        });
        let world = PhysicsWorld::build(
            vec![plat],
            &[],
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            40.0,
        );
        let cfg = CharacterPhysics::default();
        let mut sim = SimState {
            pos: Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            vel: Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            grounded: true,
            in_water: false,
            standing_on: Some(0),
        };
        for i in 0..30 {
            step_character(&mut sim, (0.0, 0.0), false, &world, i as f64 * cfg.dt, &cfg);
        }
        assert!(
            (sim.pos.x - 10.0).abs() < 0.25,
            "expected ~10 studs carry, got {}",
            sim.pos.x
        );
    }

    #[test]
    fn mpc_does_not_freeze_on_close_waypoint() {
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
        let world = PhysicsWorld::build(
            vec![floor],
            &[],
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            30.0,
        );
        let cfg = CharacterPhysics::default();
        let init = SimState {
            pos: Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            vel: Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            grounded: true,
            in_water: false,
            standing_on: Some(0),
        };
        let decision = choose_best_action(
            &init,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: -2.5,
            },
            ident(),
            &world,
            &cfg,
            0.6,
        );
        assert_eq!(
            decision.keys,
            vec!["W".to_string()],
            "should walk through close waypoint, not idle"
        );
        assert!(!decision.jump);
    }

    #[test]
    fn mpc_sets_avoided_hazard_on_narrow_bridge() {
        let bridge = Obb::new(
            Vec3 {
                x: 0.0,
                y: 13.5,
                z: -10.0,
            },
            ident(),
            Vec3 {
                x: 4.0,
                y: 1.0,
                z: 30.0,
            },
            "Part".into(),
            "NarrowBridge".into(),
        );
        let world = PhysicsWorld::build(
            vec![bridge],
            &[],
            Vec3 {
                x: 0.0,
                y: 14.0,
                z: 0.0,
            },
            40.0,
        );
        let cfg = CharacterPhysics::default();
        let init = SimState {
            pos: Vec3 {
                x: 0.0,
                y: 14.0,
                z: 0.0,
            },
            vel: Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            grounded: true,
            in_water: false,
            standing_on: Some(0),
        };
        let decision = choose_best_action(
            &init,
            Vec3 {
                x: 6.0,
                y: 14.0,
                z: -14.0,
            },
            ident(),
            &world,
            &cfg,
            0.65,
        );
        assert!(!decision.fell_off);
        assert!(
            decision.avoided_hazard,
            "expected avoided_hazard=true when steering away from drop, got {:?}",
            decision
        );
    }

    #[test]
    fn step_character_slides_along_diagonal_wall() {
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
        let s = std::f64::consts::FRAC_1_SQRT_2;
        let rot45 = [s, 0.0, -s, 0.0, 1.0, 0.0, s, 0.0, s];
        let wall = Obb::new(
            Vec3 {
                x: 0.0,
                y: 5.0,
                z: -2.5,
            },
            rot45,
            Vec3 {
                x: 20.0,
                y: 10.0,
                z: 1.0,
            },
            "Part".into(),
            "DiagWall".into(),
        );
        let world = PhysicsWorld::build(
            vec![floor, wall],
            &[],
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            30.0,
        );
        let cfg = CharacterPhysics::default();
        let mut sim = SimState {
            pos: Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            vel: Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            grounded: true,
            in_water: false,
            standing_on: Some(0),
        };
        for i in 0..15 {
            step_character(
                &mut sim,
                (0.0, -1.0),
                false,
                &world,
                i as f64 * cfg.dt,
                &cfg,
            );
        }
        let moved = sim.pos.x.hypot(sim.pos.z);
        assert!(
            moved > 1.5,
            "expected smooth diagonal wall sliding, moved only {moved:.2}"
        );
    }

    #[test]
    fn water_surface_lookup_is_accurate_with_thousands_of_voxels() {
        let mut water_src = Vec::with_capacity(4000);
        for ix in -20..20 {
            for iz in -50..50 {
                water_src.push(TerrainVoxel {
                    x: ix as f64 * 4.0,
                    y: 0.0,
                    z: iz as f64 * 4.0,
                    material_id: 1,
                    material: "Water".into(),
                    occupancy: 0.0,
                    water_occupancy: 0.75,
                });
            }
        }
        let refs: Vec<&TerrainVoxel> = water_src.iter().collect();
        let world = PhysicsWorld::build(
            vec![],
            &refs,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            240.0,
        );
        let surf = world
            .water_surface_at(4.0, 8.0)
            .expect("water surface should be found");
        assert!((surf - 1.0).abs() < 1e-5);
        assert!(world.water_surface_at(220.0, 220.0).is_none());
    }
}
