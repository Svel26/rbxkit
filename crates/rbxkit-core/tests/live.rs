//! Live smoke tests against a running Roblox client (ROADMAP M1 acceptance).
//!
//! These tests read a live client — nothing is mocked. Start a game, then:
//!
//! ```text
//! cargo test -p rbxkit-core --features live --test live -- --nocapture
//! ```
//!
//! Game-independent assertions (tree shape, monotonic
//! `Workspace.DistributedGameTime`, camera CFrame orthonormality) always
//! run; game-dependent ones (player properties, `NumberValue`) are skipped
//! with a note when the running game lacks those instances.

#![cfg(feature = "live")]

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc;
use std::sync::Arc;
use std::time::{Duration, Instant};

use serde_json::Value;

use rbxkit_core::attach::Attachment;
use rbxkit_core::datamodel::{self, TreeNode, TreeOptions};
use rbxkit_core::error::Error;
use rbxkit_core::memory::Memory;
use rbxkit_core::offsets::{self, Offsets};
use rbxkit_core::props::{self, GetResult};
use rbxkit_core::watch::{self, WatchEvent, WatchOptions, WatchSpec};

/// One attached client + loaded offsets + resolved DataModel.
struct Live {
    /// Kept attached for test metadata; `Memory` holds an `Arc<OwnedHandle>`.
    #[allow(dead_code)]
    attachment: Attachment,
    memory: Memory,
    offsets: Offsets,
    data_model: u64,
}

fn live() -> Live {
    let attachment = Attachment::attach(None).expect("is a Roblox client running?");
    let memory = Memory::new(attachment.handle());
    // Tests run with CWD = the crate directory; anchor the offsets search at
    // the workspace's `offsets/` folder instead.
    let offsets_dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../offsets");
    let offset_file = offsets::load(Some(&offsets_dir), &attachment.client_version)
        .unwrap_or_else(|err| panic!("offsets for {} — {err}", attachment.client_version));
    let offsets = Offsets::from_file(&offset_file);
    let data_model = datamodel::find_data_model(&memory, &offsets, attachment.module_base)
        .expect("FakeDataModel -> DataModel chain");
    Live {
        attachment,
        memory,
        offsets,
        data_model,
    }
}

impl Live {
    fn get(&self, path: &str, property: &str) -> Result<GetResult, Error> {
        props::get(&self.memory, &self.offsets, self.data_model, path, property)
    }

    /// [`Live::get`] expecting a decoded value; panics otherwise.
    fn get_value(&self, path: &str, property: &str) -> (String, Value) {
        let result = self
            .get(path, property)
            .unwrap_or_else(|err| panic!("get {path}.{property} — {err}"));
        match result {
            GetResult::Supported { r#type, value, .. } => (r#type, value),
            GetResult::Unsupported {
                class, property, ..
            } => {
                panic!("{class}.{property} is not decoded (expected supported)")
            }
        }
    }

    /// Walk the subtree at `root` (`""` = the DataModel itself).
    fn walk(&self, root: &str, depth: Option<u32>) -> datamodel::TreeDump {
        let addr = datamodel::resolve_path(&self.memory, &self.offsets, self.data_model, root)
            .unwrap_or_else(|err| panic!("resolve '{root}' — {err}"));
        datamodel::walk(
            &self.memory,
            &self.offsets,
            addr,
            &TreeOptions {
                max_depth: depth,
                ..TreeOptions::default()
            },
        )
        .expect("tree walk")
    }
}

/// The tree walk reaches the standard DataModel children with readable
/// names and classes.
#[test]
fn tree_walk_finds_workspace_and_players() {
    let live = live();
    let dump = live.walk("", Some(1));
    assert_eq!(dump.root.class, "DataModel");
    let names: Vec<&str> = dump
        .root
        .children
        .iter()
        .map(|child| child.name.as_str())
        .collect();
    for expected in ["Workspace", "Players", "Lighting"] {
        assert!(names.contains(&expected), "root children: {names:?}");
    }
}

/// `Workspace.DistributedGameTime` is an f64 (`"number"`) and monotonic
/// across reads; `FallenPartsDestroyHeight` is a negative f32.
#[test]
fn workspace_time_properties() {
    let live = live();
    let (t1_type, t1) = live.get_value("Workspace", "DistributedGameTime");
    assert_eq!(t1_type, "number");
    let t1 = t1.as_f64().expect("DistributedGameTime is a number");
    assert!(t1 >= 0.0, "{t1}");

    std::thread::sleep(Duration::from_millis(400));
    let (_, t2) = live.get_value("Workspace", "DistributedGameTime");
    let t2 = t2.as_f64().expect("number");
    assert!(t2 >= t1, "DistributedGameTime went backwards: {t1} -> {t2}");

    let (fpdh_type, fpdh) = live.get_value("Workspace", "FallenPartsDestroyHeight");
    assert_eq!(fpdh_type, "float");
    assert!(fpdh.as_f64().expect("float") < 0.0, "{fpdh:?}");
}

/// Player properties on the first player of the running game: `UserId`
/// (`"int"`, > 0), `Character.Humanoid.Health` (`"float"`, within
/// `0..=MaxHealth`), `TeamColor` (`"BrickColor"`), and `AccountAge` reported
/// in the exact §5.2 unsupported shape — the offset exists (added by
/// `offsets update`) but no decoder spec covers it yet.
#[test]
fn player_properties_and_unsupported_shape() {
    let live = live();
    let players = live.walk("Players", Some(1));
    if players.root.children.is_empty() {
        eprintln!("no players in the running game — skipped");
        return;
    }
    let player = &players.root.children[0];
    assert_eq!(
        player.class, "Player",
        "Players' children are Player instances"
    );
    let name = &player.name;

    let (user_id_type, user_id) = live.get_value(&format!("Players.{name}"), "UserId");
    assert_eq!(user_id_type, "int");
    assert!(user_id.as_i64().is_some_and(|id| id > 0), "{user_id:?}");

    let (tc_type, tc) = live.get_value(&format!("Players.{name}"), "TeamColor");
    assert_eq!(tc_type, "BrickColor");
    assert!(tc["number"].as_u64().is_some(), "{tc:?}");

    // The character may still be loading right after a join — tolerate that.
    match live.get(&format!("Players.{name}"), "Character.Humanoid.Health") {
        Ok(GetResult::Supported { r#type, value, .. }) => {
            assert_eq!(r#type, "float");
            let health = value.as_f64().expect("float");
            let (_, max_health) =
                live.get_value(&format!("Players.{name}.Character.Humanoid"), "MaxHealth");
            let max_health = max_health.as_f64().expect("float");
            assert!(
                (0.0..=max_health).contains(&health),
                "health {health} outside 0..={max_health}"
            );
        }
        Ok(GetResult::Unsupported { .. }) => panic!("Humanoid.Health should be decoded"),
        Err(err) => eprintln!("character not ready ({err}) — health check skipped"),
    }

    // §5.2 unsupported contract: exactly {supported, class, property}.
    let result = live
        .get(&format!("Players.{name}"), "AccountAge")
        .expect("AccountAge read should not fail");
    let json = serde_json::to_value(&result).expect("serializes");
    let obj = json.as_object().expect("object");
    assert_eq!(obj.len(), 3, "exactly three keys: {json}");
    assert_eq!(obj["supported"], Value::Bool(false));
    assert_eq!(obj["class"], Value::String("Player".into()));
    assert_eq!(obj["property"], Value::String("AccountAge".into()));
}

/// M5 decoders and world geometry against the rbxkit testing place.
/// Skips gracefully if the running game lacks `Workspace.NavFixtures`.
#[test]
fn m5_decoders_and_world_geometry() {
    use rbxkit_core::project::Vec3;
    use rbxkit_core::world::{self, PartsQuery, TerrainQuery};

    let live = live();
    if datamodel::resolve_path(
        &live.memory,
        &live.offsets,
        live.data_model,
        "Workspace.NavFixtures",
    )
    .is_err()
    {
        eprintln!("Workspace.NavFixtures not present in running game — skipped");
        return;
    }

    // TeamColor (Bright red = 21)
    let (ty, tc) = live.get_value("Workspace.TeamFixture", "TeamColor");
    assert_eq!(ty, "BrickColor");
    assert_eq!(tc["number"], 21);
    assert_eq!(tc["name"], "Bright red");

    // BillboardGui.Size (UDim2 10,0,2.5,0)
    let (ty, sz) = live.get_value(
        "Workspace.NavFixtures.TerrainMarkers.TerrainHillCenter.Label",
        "Size",
    );
    assert_eq!(ty, "UDim2");
    assert_eq!(sz["x"]["scale"], 10.0);
    assert_eq!(sz["x"]["offset"], 0);
    assert_eq!(sz["y"]["scale"], 2.5);
    assert_eq!(sz["y"]["offset"], 0);

    // CollisionGroup strings + matrix
    let (_, g_pass) = live.get_value(
        "Workspace.NavFixtures.CollisionGroups.PassableWall",
        "CollisionGroup",
    );
    let (_, g_solid) = live.get_value(
        "Workspace.NavFixtures.CollisionGroups.SolidGroupWall",
        "CollisionGroup",
    );
    let (_, g_self) = live.get_value(
        "Workspace.NavFixtures.CollisionGroups.SelfOnlyWall",
        "CollisionGroup",
    );
    let (_, g_bp) = live.get_value("Workspace.Baseplate", "CollisionGroup");
    assert_eq!(g_pass, "RbxKitPassable");
    assert_eq!(g_solid, "RbxKitSolid");
    assert_eq!(g_self, "RbxKitSelfOnly");
    assert_eq!(g_bp, "Default");

    let cgt =
        world::read_collision_groups(&live.memory, &live.offsets, live.data_model).expect("cgt");
    assert!(!cgt.collides(0, 1));
    assert!(cgt.collides(0, 2));
    assert!(!cgt.collides(0, 3));
    assert!(cgt.collides(3, 3));

    // CSG CollisionFidelity + convex hulls
    let (ty, fid_box) = live.get_value(
        "Workspace.NavFixtures.CSGFixtures.Arch_Box",
        "CollisionFidelity",
    );
    assert_eq!(ty, "CollisionFidelity");
    assert_eq!(fid_box["name"], "Box");
    let (_, fid_hull) = live.get_value(
        "Workspace.NavFixtures.CSGFixtures.Arch_Hull",
        "CollisionFidelity",
    );
    assert_eq!(fid_hull["name"], "Hull");
    let (_, fid_prec) = live.get_value(
        "Workspace.NavFixtures.CSGFixtures.Arch_Precise",
        "CollisionFidelity",
    );
    assert_eq!(fid_prec["name"], "PreciseConvexDecomposition");

    let csg_parts = world::collect_parts(
        &live.memory,
        &live.offsets,
        live.data_model,
        &PartsQuery {
            root_path: Some("Workspace.NavFixtures.CSGFixtures".into()),
            include_hulls: true,
            ..Default::default()
        },
    )
    .expect("collect CSG");
    let arch_precise = csg_parts
        .iter()
        .find(|p| p.path.ends_with("Arch_Precise"))
        .expect("Arch_Precise");
    let arch_hull = csg_parts
        .iter()
        .find(|p| p.path.ends_with("Arch_Hull"))
        .expect("Arch_Hull");
    let arch_box = csg_parts
        .iter()
        .find(|p| p.path.ends_with("Arch_Box"))
        .expect("Arch_Box");
    let arch_precise_hulls = arch_precise.collision_hulls.as_ref().unwrap();
    let arch_hull_hulls = arch_hull.collision_hulls.as_ref().unwrap();
    assert_eq!(arch_precise_hulls.len(), 3);
    assert_eq!(arch_hull_hulls.len(), 1);
    assert!(arch_box.collision_hulls.is_none());
    // Arch_Hull is an exact axis-aligned box -> no extra half-space planes.
    assert!(arch_hull_hulls[0].planes.is_none());
    // Arch_Precise splits into 3 mitered trapezoid hulls -> non-empty planes on each.
    for (i, h) in arch_precise_hulls.iter().enumerate() {
        assert!(
            h.planes.as_ref().is_some_and(|p| !p.is_empty()),
            "expected convex hull planes on Arch_Precise child[{i}]"
        );
    }

    // Terrain SmoothGrid voxels (Rock, Grass, Sand, Water)
    let voxels = world::collect_terrain_voxels(
        &live.memory,
        &live.offsets,
        live.data_model,
        &TerrainQuery {
            center: Some(Vec3 {
                x: -50.0,
                y: 8.0,
                z: -50.0,
            }),
            radius: Some(60.0),
            ..Default::default()
        },
    )
    .expect("terrain voxels");
    assert!(!voxels.is_empty(), "expected terrain voxels");
    for mat in ["Rock", "Grass", "Sand", "Water"] {
        assert!(
            voxels.iter().any(|v| v.material == mat),
            "missing terrain material {mat}"
        );
    }
    println!(
        "M5 live OK: cgt={} groups, Arch_Precise hulls=3, voxels={}",
        cgt.groups.len(),
        voxels.len()
    );
}

/// Live end-to-end check for the safe-Rust 3-tier planner (`nav::plan_live`).
#[test]
fn rust_nav_planner_live() {
    use rbxkit_core::nav::{self, LivePlanRequest, NavMode, PlanOptions};
    use rbxkit_core::project::Vec3;

    let live = live();
    if datamodel::resolve_path(
        &live.memory,
        &live.offsets,
        live.data_model,
        "Workspace.NavFixtures",
    )
    .is_err()
    {
        eprintln!("Workspace.NavFixtures not present in running game — skipped");
        return;
    }

    // Arch_Precise: straight through tunnel.
    let p_prec = nav::plan_live(
        &live.memory,
        &live.offsets,
        live.data_model,
        &LivePlanRequest {
            start: Some(Vec3 {
                x: 68.0,
                y: 0.0,
                z: -72.0,
            }),
            goal: Some(Vec3 {
                x: 68.0,
                y: 0.0,
                z: -58.0,
            }),
            collider_group: Some(0),
            include_terrain: false,
            options: PlanOptions {
                mode: NavMode::Grid25D,
                cell_size: 1.0,
                ..Default::default()
            },
            ..Default::default()
        },
    )
    .expect("plan Arch_Precise");
    assert!(p_prec.found);
    let prec_dx = p_prec
        .waypoints
        .iter()
        .map(|w| (w.x - 68.0).abs())
        .fold(0.0_f64, f64::max);
    assert!(prec_dx < 2.0, "Arch_Precise max_dx={prec_dx}");
    assert!(
        p_prec.duration_ms < 200.0,
        "duration={:.2}ms",
        p_prec.duration_ms
    );

    // Arch_Box: detours around arch.
    let p_box = nav::plan_live(
        &live.memory,
        &live.offsets,
        live.data_model,
        &LivePlanRequest {
            start: Some(Vec3 {
                x: 28.0,
                y: 0.0,
                z: -72.0,
            }),
            goal: Some(Vec3 {
                x: 28.0,
                y: 0.0,
                z: -58.0,
            }),
            collider_group: Some(0),
            include_terrain: false,
            options: PlanOptions {
                mode: NavMode::Grid25D,
                cell_size: 1.0,
                ..Default::default()
            },
            ..Default::default()
        },
    )
    .expect("plan Arch_Box");
    assert!(p_box.found);
    let box_dx = p_box
        .waypoints
        .iter()
        .map(|w| (w.x - 28.0).abs())
        .fold(0.0_f64, f64::max);
    assert!(box_dx > 7.0, "Arch_Box max_dx={box_dx}");

    // CollisionGroup: PassableWall straight vs SolidGroupWall detour.
    let p_pass = nav::plan_live(
        &live.memory,
        &live.offsets,
        live.data_model,
        &LivePlanRequest {
            start: Some(Vec3 {
                x: -10.0,
                y: 0.0,
                z: 32.0,
            }),
            goal: Some(Vec3 {
                x: -10.0,
                y: 0.0,
                z: 48.0,
            }),
            collider_group: Some(0),
            include_terrain: false,
            options: PlanOptions {
                mode: NavMode::Grid25D,
                cell_size: 1.0,
                ..Default::default()
            },
            ..Default::default()
        },
    )
    .expect("plan PassableWall");
    assert!(p_pass.found);
    let pass_dx = p_pass
        .waypoints
        .iter()
        .map(|w| (w.x + 10.0).abs())
        .fold(0.0_f64, f64::max);
    assert!(pass_dx < 2.0, "PassableWall max_dx={pass_dx}");

    let p_solid = nav::plan_live(
        &live.memory,
        &live.offsets,
        live.data_model,
        &LivePlanRequest {
            start: Some(Vec3 {
                x: 4.0,
                y: 0.0,
                z: 32.0,
            }),
            goal: Some(Vec3 {
                x: 4.0,
                y: 0.0,
                z: 48.0,
            }),
            collider_group: Some(0),
            include_terrain: false,
            options: PlanOptions {
                mode: NavMode::Grid25D,
                cell_size: 1.0,
                ..Default::default()
            },
            ..Default::default()
        },
    )
    .expect("plan SolidGroupWall");
    assert!(p_solid.found);
    let solid_dx = p_solid
        .waypoints
        .iter()
        .map(|w| (w.x - 4.0).abs())
        .fold(0.0_f64, f64::max);
    assert!(solid_dx > 5.0, "SolidGroupWall max_dx={solid_dx}");

    // Terrain ramp/hill/water.
    let p_ter = nav::plan_live(
        &live.memory,
        &live.offsets,
        live.data_model,
        &LivePlanRequest {
            start: Some(Vec3 {
                x: -42.0,
                y: 2.0,
                z: -13.0,
            }),
            goal: Some(Vec3 {
                x: -34.0,
                y: 8.0,
                z: -56.0,
            }),
            collider_group: Some(0),
            include_terrain: true,
            options: PlanOptions {
                mode: NavMode::Grid25D,
                cell_size: 2.0,
                ..Default::default()
            },
            ..Default::default()
        },
    )
    .expect("plan terrain");
    assert!(p_ter.found);
    assert!(p_ter.voxels_count > 0);

    // TrussLadder -> UpperPlatform climb.
    let p_climb = nav::plan_live(
        &live.memory,
        &live.offsets,
        live.data_model,
        &LivePlanRequest {
            start: Some(Vec3 {
                x: 46.0,
                y: 0.0,
                z: 30.0,
            }),
            goal: Some(Vec3 {
                x: 46.0,
                y: 16.0,
                z: 42.0,
            }),
            collider_group: Some(0),
            include_terrain: false,
            options: PlanOptions {
                mode: NavMode::Auto,
                cell_size: 2.0,
                ..Default::default()
            },
            ..Default::default()
        },
    )
    .expect("plan truss climb");
    assert!(p_climb.found, "expected climb route onto UpperPlatform");
    assert!(
        p_climb.waypoints.last().unwrap().y >= 15.0,
        "final wp: {:?}",
        p_climb.waypoints.last()
    );
    assert!(
        p_climb.waypoints.iter().any(|w| w.climb),
        "expected climb waypoint: {:?}",
        p_climb.waypoints
    );

    println!(
        "rust_nav_planner_live OK: precise={:.2}ms box={:.2}ms terrain={:.2}ms ({} vox) climb={} wps ({:.2}ms)",
        p_prec.duration_ms,
        p_box.duration_ms,
        p_ter.duration_ms,
        p_ter.voxels_count,
        p_climb.waypoints.len(),
        p_climb.duration_ms
    );
}

/// Live test for `MotionTracker`, swept moving obstacles, and moving platforms.
#[test]
fn dynamic_obstacles_and_moving_platforms_live() {
    use rbxkit_core::nav::{self, LivePlanRequest, NavMode, PlanOptions};
    use rbxkit_core::project::Vec3;
    use rbxkit_core::world::{self, MotionTracker, PartsQuery};

    let live = live();
    if datamodel::resolve_path(
        &live.memory,
        &live.offsets,
        live.data_model,
        "Workspace.NavFixtures.ClimbingAndDynamic",
    )
    .is_err()
    {
        eprintln!("Workspace.NavFixtures.ClimbingAndDynamic not present — skipped");
        return;
    }

    let q = PartsQuery {
        root_path: Some("Workspace.NavFixtures.ClimbingAndDynamic".into()),
        only_collidable: true,
        ..Default::default()
    };
    let mut tracker = MotionTracker::new();
    let mut s0 =
        world::collect_parts(&live.memory, &live.offsets, live.data_model, &q).expect("collect s0");
    tracker.update(&mut s0, Instant::now());

    // Sample twice (retry once if either oscillating part happened to be right at its peak).
    let mut obs_speed = 0.0;
    let mut plat_speed = 0.0;
    let mut start_speed = 0.0;
    let mut end_speed = 0.0;
    for wait_ms in [120u64, 250u64] {
        std::thread::sleep(Duration::from_millis(wait_ms));
        let mut s = world::collect_parts(&live.memory, &live.offsets, live.data_model, &q)
            .expect("collect s");
        tracker.update(&mut s, Instant::now());
        obs_speed = s
            .iter()
            .find(|p| p.path.ends_with("MovingObstacle"))
            .map(world::part_speed)
            .unwrap_or(0.0);
        plat_speed = s
            .iter()
            .find(|p| p.path.ends_with("MovingPlatform"))
            .map(world::part_speed)
            .unwrap_or(0.0);
        start_speed = s
            .iter()
            .find(|p| p.path.ends_with("StartLedge"))
            .map(world::part_speed)
            .unwrap_or(0.0);
        end_speed = s
            .iter()
            .find(|p| p.path.ends_with("EndLedge"))
            .map(world::part_speed)
            .unwrap_or(0.0);
        if obs_speed >= 0.5 && plat_speed >= 0.5 {
            break;
        }
    }
    assert!(obs_speed >= 0.5, "MovingObstacle speed={obs_speed}");
    assert!(plat_speed >= 0.5, "MovingPlatform speed={plat_speed}");
    assert!(start_speed < 0.25, "StartLedge speed={start_speed}");
    assert!(end_speed < 0.25, "EndLedge speed={end_speed}");

    // Plan across MovingObstacle lane.
    let p_obs = nav::plan_live(
        &live.memory,
        &live.offsets,
        live.data_model,
        &LivePlanRequest {
            start: Some(Vec3 {
                x: 74.0,
                y: 0.0,
                z: 14.0,
            }),
            goal: Some(Vec3 {
                x: 74.0,
                y: 0.0,
                z: 30.0,
            }),
            collider_group: Some(0),
            include_terrain: false,
            dynamic_window_ms: 120,
            options: PlanOptions {
                mode: NavMode::Grid25D,
                cell_size: 1.0,
                ..Default::default()
            },
            ..Default::default()
        },
    )
    .expect("plan MovingObstacle lane");
    assert!(p_obs.found);
    assert!(
        p_obs.moving_parts_count >= 1,
        "expected moving_parts_count >= 1, got {}",
        p_obs.moving_parts_count
    );

    // Plan across MovingPlatform (StartLedge -> MovingPlatform -> EndLedge).
    let p_plat = nav::plan_live(
        &live.memory,
        &live.offsets,
        live.data_model,
        &LivePlanRequest {
            start: Some(Vec3 {
                x: 60.0,
                y: 5.0,
                z: 42.0,
            }),
            goal: Some(Vec3 {
                x: 88.0,
                y: 5.0,
                z: 42.0,
            }),
            collider_group: Some(0),
            include_terrain: false,
            dynamic_window_ms: 120,
            options: PlanOptions {
                mode: NavMode::Auto,
                cell_size: 2.0,
                ..Default::default()
            },
            ..Default::default()
        },
    )
    .expect("plan MovingPlatform");
    assert!(p_plat.found, "expected route across MovingPlatform");
    assert!(
        p_plat.waypoints.iter().any(|w| {
            w.platform.as_deref() == Some("Workspace.NavFixtures.ClimbingAndDynamic.MovingPlatform")
        }),
        "expected MovingPlatform waypoint: {:?}",
        p_plat.waypoints
    );

    println!(
        "dynamic live OK: obs={obs_speed:.2} st/s plat={plat_speed:.2} st/s moving_parts={} plat_wps={}",
        p_obs.moving_parts_count,
        p_plat.waypoints.len()
    );
}

/// The current camera's CFrame decodes to a valid rotation: unit-length,
/// mutually orthogonal rows (f32 precision) and a finite position.
#[test]
fn camera_cframe_is_orthonormal() {
    let live = live();
    let value = match live.get("Workspace", "CurrentCamera.CFrame") {
        Ok(GetResult::Supported { value, .. }) => value,
        Ok(GetResult::Unsupported { .. }) => panic!("Camera.CFrame should be decoded"),
        Err(err) => {
            eprintln!("no current camera ({err}) — skipped");
            return;
        }
    };

    let rotation = &value["rotation"];
    let m = |key: &str| {
        rotation[key]
            .as_f64()
            .unwrap_or_else(|| panic!("rotation.{key}"))
    };
    let row = |a: f64, b: f64, c: f64| (a, b, c);
    let dot = |x: (f64, f64, f64), y: (f64, f64, f64)| x.0 * y.0 + x.1 * y.1 + x.2 * y.2;
    let r1 = row(m("m11"), m("m12"), m("m13"));
    let r2 = row(m("m21"), m("m22"), m("m23"));
    let r3 = row(m("m31"), m("m32"), m("m33"));

    const EPS: f64 = 0.01; // f32 precision
    assert!((dot(r1, r1) - 1.0).abs() < EPS, "row 1 not unit: {r1:?}");
    assert!((dot(r2, r2) - 1.0).abs() < EPS, "row 2 not unit: {r2:?}");
    assert!((dot(r3, r3) - 1.0).abs() < EPS, "row 3 not unit: {r3:?}");
    assert!(dot(r1, r2).abs() < EPS, "rows 1·2 = {}", dot(r1, r2));
    assert!(dot(r1, r3).abs() < EPS, "rows 1·3 = {}", dot(r1, r3));
    assert!(dot(r2, r3).abs() < EPS, "rows 2·3 = {}", dot(r2, r3));

    let position = &value["position"];
    for axis in ["x", "y", "z"] {
        assert!(
            position[axis].as_f64().is_some_and(f64::is_finite),
            "position.{axis} is not finite"
        );
    }
}

/// If the running game contains a `NumberValue`, its `.Value` decodes as an
/// f64 (`"number"`).
#[test]
fn number_value_decodes_as_f64() {
    let live = live();
    let dump = datamodel::walk(
        &live.memory,
        &live.offsets,
        live.data_model,
        &TreeOptions::default(),
    )
    .expect("full tree walk");
    match find_first(&dump.root, "NumberValue") {
        Some(node) => {
            let (r#type, value) = live.get_value(&node.path, "Value");
            assert_eq!(r#type, "number", "NumberValue.Value is f64");
            assert!(value.as_f64().is_some(), "{value:?}");
            println!("{} = {}", node.path, value);
        }
        None => eprintln!("no NumberValue in the running game — skipped"),
    }
}

fn find_first<'a>(node: &'a TreeNode, class: &str) -> Option<&'a TreeNode> {
    if node.class == class {
        return Some(node);
    }
    node.children
        .iter()
        .find_map(|child| find_first(child, class))
}

/// The watch engine detects a monotonically increasing property. M1
/// acceptance: within two poll intervals at `--hz 4` (≤ 0.5 s); allow 5 s
/// for scheduling jitter.
#[test]
fn watch_detects_distributed_game_time() {
    let Live {
        attachment: _attachment,
        memory,
        offsets,
        data_model,
    } = live();
    let spec = WatchSpec::parse("Workspace.DistributedGameTime").expect("valid spec");
    let options = WatchOptions {
        specs: vec![spec],
        tree: false,
        hz: 4,
    };
    let (tx, rx) = mpsc::channel();
    let stop = Arc::new(AtomicBool::new(false));
    let stop_worker = Arc::clone(&stop);

    // `Memory` holds an `Arc<OwnedHandle>`, so the handle stays valid on the
    // worker thread until the worker finishes.
    let worker = std::thread::spawn(move || {
        watch::run(&memory, &offsets, data_model, &options, &stop_worker, tx);
    });

    let deadline = Instant::now() + Duration::from_secs(5);
    let mut change = None;
    while Instant::now() < deadline && change.is_none() {
        match rx.recv_timeout(Duration::from_millis(200)) {
            Ok(WatchEvent::PropertyChanged { path, old, new, .. }) => {
                if let (Some(old), Some(new)) = (old.as_f64(), new.as_f64()) {
                    if new > old {
                        change = Some((path, old, new));
                    }
                }
            }
            Ok(_) => {}
            Err(mpsc::RecvTimeoutError::Disconnected) => break,
            Err(mpsc::RecvTimeoutError::Timeout) => {}
        }
    }

    stop.store(true, Ordering::Relaxed);
    let _ = worker.join();

    let (path, old, new) = change.expect(
        "no DistributedGameTime change within 5 s at 4 Hz (acceptance: two poll intervals)",
    );
    assert_eq!(path, "Workspace.DistributedGameTime");
    println!("observed {old} -> {new}");
}

/// Project a live BasePart (or `Workspace.Baseplate`) through the current
/// camera and assert finite distance and screen coordinates.
#[test]
fn project_camera_and_part() {
    use rbxkit_core::project::{self, Viewport};

    let live = live();
    let viewport = match live.attachment.window.as_ref() {
        Some(window) => Viewport::from_window(window),
        None => {
            eprintln!("no visible Roblox window — skipped");
            return;
        }
    };
    let dump = live.walk("Workspace", Some(2));
    let Some(part) = find_first(&dump.root, "Part")
        .or_else(|| find_first(&dump.root, "MeshPart"))
        .or_else(|| find_first(&dump.root, "SpawnLocation"))
    else {
        eprintln!("no BasePart under Workspace — skipped");
        return;
    };
    let full_path = format!("Workspace.{}", part.path);
    let proj = project::project_path(
        &live.memory,
        &live.offsets,
        live.data_model,
        &full_path,
        &viewport,
    )
    .expect("project_path");
    assert!(proj.distance.is_finite(), "{proj:?}");
    assert!(
        proj.screen.x.is_finite() && proj.screen.y.is_finite(),
        "{proj:?}"
    );
    println!(
        "projected {full_path} -> ({:.1}, {:.1}) visible={}",
        proj.screen.x, proj.screen.y, proj.visible
    );
}

/// Capture one frame of the Roblox client area and verify buffer dimensions.
#[test]
fn vision_captures_window() {
    use rbxkit_core::vision::{self, CaptureRect};

    let live = live();
    let Some(window) = live.attachment.window.as_ref() else {
        eprintln!("no visible Roblox window — skipped");
        return;
    };
    let rect = CaptureRect::from_window_client(window);
    let frame = vision::capture_rect(rect).expect("capture_rect");
    assert!(frame.width > 0 && frame.height > 0);
    assert_eq!(frame.rgba.len(), (frame.width * frame.height * 4) as usize);
    assert!(
        frame
            .rgba
            .as_chunks::<4>()
            .0
            .iter()
            .any(|px| px[0] != 0 || px[1] != 0 || px[2] != 0),
        "captured frame is solid black ({:?})",
        frame.backend
    );
    println!(
        "captured {}x{} via {:?}",
        frame.width, frame.height, frame.backend
    );
}
