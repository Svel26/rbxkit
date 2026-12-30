//! Persistent NDJSON session bridge for Python / external scripts.
//!
//! Keeps one `Attachment`, `Memory`, `Offsets`, `data_model`, and lazy DXGI
//! `Capturer` alive across requests, reading one JSON command per line from
//! stdin and writing one JSON response per line to stdout.
//!
//! Zero unsafe code — delegates to `attach`, `memory`, `datamodel`, `props`,
//! `project`, `vision`, and `input`.

use std::io::{BufRead, Write};
use std::path::PathBuf;
use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize};
use serde_json::{json, Value};

use crate::attach::{self, Attachment, WindowInfo};
use crate::datamodel::{self, TreeOptions};
use crate::error::{Error, Result};
use crate::input;
use crate::memory::Memory;
use crate::nav::{self, LivePlanRequest, NavMode, PlanOptions};
use crate::offsets::{self, Offsets};
use crate::physics::{self, CharacterPhysics, PhysicsWorld, SimState};
use crate::project::{self, Vec3, Viewport};
use crate::props;
use crate::time::utc_now_rfc3339;
use crate::vision::{self, CaptureRect, Capturer};
use crate::world::{
    self, CollisionGroupTable, MotionTracker, PartSnapshot, PartsQuery, TerrainQuery, TerrainVoxel,
};

fn default_tolerance() -> u8 {
    15
}

fn default_min_px() -> usize {
    1
}

fn default_threshold() -> f64 {
    0.85
}

fn default_max_results() -> usize {
    10
}

fn default_key_hold_ms() -> u64 {
    50
}

fn default_click_hold_ms() -> u64 {
    30
}

fn default_button() -> String {
    "left".to_string()
}

fn default_max_parts() -> usize {
    world::DEFAULT_MAX_PARTS
}

fn default_true() -> bool {
    true
}

fn default_min_occupancy() -> f32 {
    0.05
}

fn default_max_voxels() -> usize {
    world::DEFAULT_MAX_VOXELS
}

/// Incoming NDJSON request line.
#[derive(Debug, Clone, Deserialize)]
pub struct Request {
    #[serde(default)]
    pub id: Option<Value>,
    #[serde(flatten)]
    pub cmd: RequestCmd,
}

/// Supported session commands (`{"cmd": "...", ...}`).
#[derive(Debug, Clone, Deserialize)]
#[serde(tag = "cmd", rename_all = "snake_case")]
#[allow(clippy::large_enum_variant)]
pub enum RequestCmd {
    Ping,
    Reattach,
    Tree {
        #[serde(default)]
        path: Option<String>,
        #[serde(default)]
        depth: Option<u32>,
        #[serde(default)]
        max_children: Option<usize>,
    },
    Get {
        path: String,
        #[serde(default)]
        property: Option<String>,
    },
    Exists {
        path: String,
    },
    Project {
        path: String,
    },
    Shot {
        out: PathBuf,
        #[serde(default)]
        full_window: bool,
    },
    VisionFind {
        #[serde(default)]
        color: Option<String>,
        #[serde(default)]
        template: Option<PathBuf>,
        #[serde(default = "default_tolerance")]
        tolerance: u8,
        #[serde(default = "default_min_px")]
        min_px: usize,
        #[serde(default)]
        max_px: Option<usize>,
        #[serde(default = "default_threshold")]
        threshold: f64,
        #[serde(default = "default_max_results")]
        max_results: usize,
    },
    Key {
        key: String,
        #[serde(default = "default_key_hold_ms")]
        hold_ms: u64,
        #[serde(default)]
        jitter_ms: u64,
        #[serde(default)]
        bg: bool,
    },
    KeyDown {
        key: String,
        #[serde(default)]
        bg: bool,
    },
    KeyUp {
        key: String,
        #[serde(default)]
        bg: bool,
    },
    WorkspaceParts {
        #[serde(default)]
        root: Option<String>,
        #[serde(default)]
        center: Option<[f64; 3]>,
        #[serde(default)]
        radius: Option<f64>,
        #[serde(default = "default_max_parts")]
        max_parts: usize,
        #[serde(default)]
        exclude: Vec<String>,
        #[serde(default)]
        only_collidable: bool,
        #[serde(default)]
        collider_group: Option<u8>,
        #[serde(default = "default_true")]
        include_hulls: bool,
    },
    CollisionGroups,
    TerrainVoxels {
        #[serde(default)]
        center: Option<[f64; 3]>,
        #[serde(default)]
        radius: Option<f64>,
        #[serde(default = "default_min_occupancy")]
        min_occupancy: f32,
        #[serde(default = "default_max_voxels")]
        max_voxels: usize,
    },
    PlanPath {
        #[serde(default)]
        start: Option<[f64; 3]>,
        #[serde(default)]
        goal: Option<[f64; 3]>,
        #[serde(default)]
        target: Option<String>,
        #[serde(default)]
        mode: Option<String>,
        #[serde(default)]
        cell_size: Option<f64>,
        #[serde(default)]
        radius: Option<f64>,
        #[serde(default)]
        bounds_pad: Option<f64>,
        #[serde(default)]
        exclude: Option<Vec<String>>,
        #[serde(default)]
        collider_group: Option<u8>,
        #[serde(default = "default_true")]
        include_terrain: bool,
        #[serde(default = "default_true")]
        include_hulls: bool,
        #[serde(default)]
        debug_png: Option<PathBuf>,
        #[serde(default)]
        player_name: Option<String>,
        #[serde(default)]
        dynamic_window_ms: u64,
        #[serde(default)]
        predict_horizon_s: Option<f64>,
        #[serde(default)]
        allow_partial: bool,
        #[serde(default)]
        allow_double_jump: bool,
        #[serde(default)]
        water_level: Option<f64>,
        #[serde(default)]
        max_window: Option<f64>,
        #[serde(default)]
        blocked_points: Vec<[f64; 3]>,
    },
    PredictMove {
        waypoint: [f64; 3],
        #[serde(default)]
        horizon_s: Option<f64>,
        #[serde(default)]
        walk_speed: Option<f64>,
        #[serde(default)]
        radius: Option<f64>,
        #[serde(default)]
        exclude: Option<Vec<String>>,
        #[serde(default)]
        player_name: Option<String>,
        #[serde(default = "default_true")]
        include_terrain: bool,
        #[serde(default = "default_true")]
        include_hulls: bool,
    },
    Humanoids {
        root: String,
        #[serde(default = "default_true")]
        only_alive: bool,
    },
    Click {
        #[serde(default)]
        x: Option<i32>,
        #[serde(default)]
        y: Option<i32>,
        #[serde(default)]
        project: Option<String>,
        #[serde(default = "default_button")]
        button: String,
        #[serde(default = "default_click_hold_ms")]
        hold_ms: u64,
        #[serde(default)]
        jitter_ms: u64,
        #[serde(default)]
        bg: bool,
    },
    MouseDown {
        #[serde(default = "default_button")]
        button: String,
        #[serde(default)]
        x: Option<i32>,
        #[serde(default)]
        y: Option<i32>,
        #[serde(default)]
        project: Option<String>,
        #[serde(default)]
        bg: bool,
    },
    MouseUp {
        #[serde(default = "default_button")]
        button: String,
        #[serde(default)]
        x: Option<i32>,
        #[serde(default)]
        y: Option<i32>,
        #[serde(default)]
        project: Option<String>,
        #[serde(default)]
        bg: bool,
    },
    Move {
        x: i32,
        y: i32,
        #[serde(default)]
        relative: bool,
        #[serde(default)]
        bg: bool,
    },
    Wheel {
        delta: i32,
        #[serde(default)]
        bg: bool,
    },
    Quit,
}

/// Outgoing NDJSON response line.
#[derive(Debug, Clone, Serialize)]
#[serde(untagged)]
pub enum Response {
    Ok {
        ok: bool,
        #[serde(skip_serializing_if = "Option::is_none")]
        id: Option<Value>,
        data: Value,
    },
    Err {
        ok: bool,
        #[serde(skip_serializing_if = "Option::is_none")]
        id: Option<Value>,
        error: String,
        code: i32,
    },
}

impl Response {
    fn ok(id: Option<Value>, data: Value) -> Self {
        Response::Ok { ok: true, id, data }
    }

    fn err(id: Option<Value>, err: &Error) -> Self {
        Response::Err {
            ok: false,
            id,
            error: err.to_string(),
            code: err.exit_code(),
        }
    }
}

/// Abstract backend for [`serve_io`] (enables mock unit testing).
pub trait SessionBackend {
    fn dispatch(&mut self, cmd: RequestCmd) -> Result<Value>;
    fn is_alive(&mut self) -> bool;
    fn reattach(&mut self) -> Result<()>;
}

/// Shared snapshot cached across `plan_path` and `predict_move` calls.
struct CachedSnapshot {
    ts: Instant,
    center: Vec3,
    radius: f64,
    exclude: Vec<String>,
    collider_group: u8,
    include_terrain: bool,
    include_hulls: bool,
    parts: Vec<PartSnapshot>,
    terrain: Vec<TerrainVoxel>,
    cg_table: Option<CollisionGroupTable>,
    has_moving_parts: bool,
    physics_world: Option<PhysicsWorld>,
}

impl CachedSnapshot {
    #[allow(clippy::too_many_arguments)]
    fn matches(
        &self,
        center: Vec3,
        req_radius: f64,
        exclude: &[String],
        collider_group: u8,
        include_terrain: bool,
        include_hulls: bool,
        max_age: Duration,
        max_drift: f64,
    ) -> bool {
        self.ts.elapsed() <= max_age
            && (center.x - self.center.x).hypot(center.z - self.center.z) <= max_drift
            && self.radius >= req_radius
            && self.exclude == exclude
            && self.collider_group == collider_group
            && self.include_terrain == include_terrain
            && self.include_hulls == include_hulls
    }

    fn ensure_physics_world(&mut self) -> &PhysicsWorld {
        if self.physics_world.is_none() {
            let (obbs, water, _) = nav::expand_world(
                &self.parts,
                &self.terrain,
                Some(self.collider_group),
                self.cg_table.as_ref(),
                0.0,
            );
            let pw = PhysicsWorld::build(obbs, &water, self.center, self.radius + 10.0);
            self.physics_world = Some(pw);
        }
        self.physics_world.as_ref().expect("just initialized")
    }
}

/// Live Roblox session keeping one handle, offsets table, and DXGI capturer open.
pub struct LiveSession {
    pid_override: Option<u32>,
    offsets_dir: Option<PathBuf>,
    focus: bool,
    force_bg: bool,
    attachment: Attachment,
    memory: Memory,
    offsets: Offsets,
    data_model: u64,
    capturer: Option<Capturer>,
    motion_tracker: MotionTracker,
    cached_snapshot: Option<CachedSnapshot>,
    last_player_hrp: Option<(Vec3, Instant)>,
}

impl LiveSession {
    pub fn attach(
        pid_override: Option<u32>,
        offsets_dir: Option<PathBuf>,
        focus: bool,
        force_bg: bool,
    ) -> Result<Self> {
        let attachment = Attachment::attach(pid_override)?;
        let memory = Memory::new(attachment.handle());
        memory
            .probe(attachment.module_base)
            .map_err(|e| Error::HandleDenied {
                pid: attachment.pid,
                message: format!("handle opened but first read failed: {e}"),
            })?;
        let offset_file = offsets::load(offsets_dir.as_deref(), &attachment.client_version)?;
        let offsets = Offsets::from_file(&offset_file);
        let data_model = datamodel::find_data_model(&memory, &offsets, attachment.module_base)?;
        Ok(Self {
            pid_override,
            offsets_dir,
            focus,
            force_bg,
            attachment,
            memory,
            offsets,
            data_model,
            capturer: None,
            motion_tracker: MotionTracker::new(),
            cached_snapshot: None,
            last_player_hrp: None,
        })
    }

    fn ensure_window(&mut self) -> Result<WindowInfo> {
        if let Some(window) = &self.attachment.window {
            if let Some(fresh) = attach::refresh_window(window) {
                self.attachment.window = Some(fresh.clone());
                return Ok(fresh);
            }
        }
        let refreshed = Attachment::attach(Some(self.attachment.pid))?;
        let window = refreshed
            .window
            .clone()
            .ok_or(Error::NoMainWindow { pid: refreshed.pid })?;
        self.attachment.window = Some(window.clone());
        Ok(window)
    }

    fn maybe_focus(&mut self, bg: bool) -> Result<WindowInfo> {
        let mut window = self.ensure_window()?;
        if !bg && self.focus && !attach::is_focused(&window) {
            attach::focus_window(&window)?;
            std::thread::sleep(Duration::from_millis(50));
            if let Some(fresh) = attach::refresh_window(&window) {
                self.attachment.window = Some(fresh.clone());
                window = fresh;
            }
        }
        Ok(window)
    }

    fn capture_client(&mut self, full_window: bool) -> Result<vision::CaptureFrame> {
        let window = self.ensure_window()?;
        let rect = if full_window {
            CaptureRect::from_window_outer(&window)
        } else {
            CaptureRect::from_window_client(&window)
        };
        if self.capturer.is_none() {
            self.capturer = Some(Capturer::new(rect));
        }
        self.capturer
            .as_mut()
            .expect("just initialized")
            .capture(rect)
    }

    fn resolve_optional_point(
        &mut self,
        x: Option<i32>,
        y: Option<i32>,
        proj_path: Option<String>,
        cmd_name: &str,
    ) -> Result<Option<(i32, i32)>> {
        match proj_path {
            Some(path) => {
                let window = self.ensure_window()?;
                let viewport = Viewport::from_window(&window);
                let proj = project::project_path(
                    &self.memory,
                    &self.offsets,
                    self.data_model,
                    &path,
                    &viewport,
                )?;
                if !proj.visible {
                    return Err(Error::Other(format!(
                        "projected target '{path}' is not visible on screen"
                    )));
                }
                Ok(Some((
                    proj.screen.x.round() as i32,
                    proj.screen.y.round() as i32,
                )))
            }
            None => match (x, y) {
                (Some(x), Some(y)) => Ok(Some((x, y))),
                (None, None) => Ok(None),
                _ => Err(Error::BadArguments {
                    message: format!(
                        "{cmd_name} requires both 'x' and 'y' when passing coordinates"
                    ),
                }),
            },
        }
    }

    fn info_json(&self) -> Value {
        json!({
            "pid": self.attachment.pid,
            "clientVersion": self.attachment.client_version,
            "moduleBase": format!("0x{:x}", self.attachment.module_base),
            "access": "read-only",
            "window": self.attachment.window.as_ref().map(|w| json!({
                "title": w.title,
                "left": w.left,
                "top": w.top,
                "width": w.width(),
                "height": w.height(),
                "clientLeft": w.client_left,
                "clientTop": w.client_top,
                "clientWidth": w.client_width(),
                "clientHeight": w.client_height(),
            })),
        })
    }
}

impl SessionBackend for LiveSession {
    fn dispatch(&mut self, cmd: RequestCmd) -> Result<Value> {
        match cmd {
            RequestCmd::Ping => {
                let _ = self.ensure_window();
                Ok(self.info_json())
            }
            RequestCmd::Reattach => {
                self.reattach()?;
                Ok(self.info_json())
            }
            RequestCmd::Tree {
                path,
                depth,
                max_children,
            } => {
                let root = match path.as_deref() {
                    Some(p) if !p.is_empty() => {
                        datamodel::resolve_path(&self.memory, &self.offsets, self.data_model, p)?
                    }
                    _ => self.data_model,
                };
                let opts = TreeOptions {
                    max_depth: depth,
                    max_children: max_children.unwrap_or(datamodel::DEFAULT_MAX_CHILDREN),
                    max_nodes: datamodel::DEFAULT_MAX_NODES,
                };
                let dump = datamodel::walk(&self.memory, &self.offsets, root, &opts)?;
                Ok(json!({
                    "clientVersion": self.attachment.client_version,
                    "capturedAt": utc_now_rfc3339(),
                    "truncated": dump.truncated,
                    "nodes": dump.nodes,
                    "root": dump.root,
                }))
            }
            RequestCmd::Get { path, property } => {
                let (inst_path, prop) = match property {
                    Some(prop) => (path, prop),
                    None => match path.rsplit_once('.') {
                        Some((p, pr)) => (p.to_string(), pr.to_string()),
                        None => {
                            return Err(Error::BadArguments {
                                message: format!(
                                    "'{path}' has no property — pass <path>.<property> or 'property'"
                                ),
                            });
                        }
                    },
                };
                let result = props::get(
                    &self.memory,
                    &self.offsets,
                    self.data_model,
                    &inst_path,
                    &prop,
                )?;
                serde_json::to_value(result).map_err(|e| Error::Other(e.to_string()))
            }
            RequestCmd::Exists { path } => {
                let exists = match datamodel::resolve_path(
                    &self.memory,
                    &self.offsets,
                    self.data_model,
                    &path,
                ) {
                    Ok(_) => true,
                    Err(Error::PathNotFound { .. }) => false,
                    Err(err) => return Err(err),
                };
                Ok(json!({ "path": path, "exists": exists }))
            }
            RequestCmd::Project { path } => {
                let window = self.ensure_window()?;
                let viewport = Viewport::from_window(&window);
                let proj = project::project_path(
                    &self.memory,
                    &self.offsets,
                    self.data_model,
                    &path,
                    &viewport,
                )?;
                Ok(json!({
                    "path": path,
                    "visible": proj.visible,
                    "inFront": proj.in_front,
                    "distance": proj.distance,
                    "screen": proj.screen,
                    "viewport": proj.viewport,
                    "world": proj.world,
                    "ndc": proj.ndc,
                }))
            }
            RequestCmd::Shot { out, full_window } => {
                let frame = self.capture_client(full_window)?;
                frame.save_png(&out)?;
                Ok(json!({
                    "path": out.display().to_string(),
                    "width": frame.width,
                    "height": frame.height,
                    "originX": frame.origin_x,
                    "originY": frame.origin_y,
                    "backend": frame.backend,
                }))
            }
            RequestCmd::VisionFind {
                color,
                template,
                tolerance,
                min_px,
                max_px,
                threshold,
                max_results,
            } => {
                if color.is_some() == template.is_some() {
                    return Err(Error::BadArguments {
                        message: "pass exactly one of 'color' or 'template'".into(),
                    });
                }
                let frame = self.capture_client(false)?;
                let img = frame.to_rgba_image()?;
                let hits = if let Some(hex) = color {
                    let rgb = vision::parse_hex_color(&hex)?;
                    let cap = max_px.unwrap_or(usize::MAX);
                    vision::find_color(&img, rgb, tolerance, min_px, cap)
                } else {
                    let tpl = template.expect("mutually exclusive checked");
                    let needle = vision::load_png(&tpl)?;
                    vision::find_template(&img, &needle, threshold, max_results)?
                };
                let rows: Vec<Value> = hits
                    .into_iter()
                    .map(|d| {
                        json!({
                            "x": d.x,
                            "y": d.y,
                            "width": d.width,
                            "height": d.height,
                            "cx": d.cx,
                            "cy": d.cy,
                            "screenX": f64::from(frame.origin_x) + d.cx,
                            "screenY": f64::from(frame.origin_y) + d.cy,
                            "area": d.area,
                            "score": d.score,
                        })
                    })
                    .collect();
                Ok(Value::Array(rows))
            }
            RequestCmd::Key {
                key,
                hold_ms,
                jitter_ms,
                bg,
            } => {
                let use_bg = bg || self.force_bg;
                let spec = input::parse_key(&key)?;
                let window = self.maybe_focus(use_bg)?;
                if use_bg {
                    input::bg_key_press(&window, spec, hold_ms, jitter_ms)?;
                } else {
                    input::key_press(spec, hold_ms, jitter_ms)?;
                }
                Ok(json!({ "ok": true }))
            }
            RequestCmd::KeyDown { key, bg } => {
                let use_bg = bg || self.force_bg;
                let spec = input::parse_key(&key)?;
                let window = self.maybe_focus(use_bg)?;
                if use_bg {
                    input::bg_key_down(&window, spec)?;
                } else {
                    input::key_down(spec)?;
                }
                Ok(json!({ "ok": true, "key": key, "down": true }))
            }
            RequestCmd::KeyUp { key, bg } => {
                let use_bg = bg || self.force_bg;
                let spec = input::parse_key(&key)?;
                let window = self.maybe_focus(use_bg)?;
                if use_bg {
                    input::bg_key_up(&window, spec)?;
                } else {
                    input::key_up(spec)?;
                }
                Ok(json!({ "ok": true, "key": key, "down": false }))
            }
            RequestCmd::WorkspaceParts {
                root,
                center,
                radius,
                max_parts,
                exclude,
                only_collidable,
                collider_group,
                include_hulls,
            } => {
                let query = PartsQuery {
                    root_path: root,
                    center: center.map(|[x, y, z]| Vec3 { x, y, z }),
                    radius,
                    max_parts,
                    exclude_prefixes: exclude,
                    only_collidable,
                    collider_group,
                    include_hulls,
                };
                let mut parts =
                    world::collect_parts(&self.memory, &self.offsets, self.data_model, &query)?;
                self.motion_tracker.update(&mut parts, Instant::now());
                serde_json::to_value(parts).map_err(|e| Error::Other(e.to_string()))
            }
            RequestCmd::CollisionGroups => {
                let table =
                    world::read_collision_groups(&self.memory, &self.offsets, self.data_model)?;
                serde_json::to_value(table).map_err(|e| Error::Other(e.to_string()))
            }
            RequestCmd::TerrainVoxels {
                center,
                radius,
                min_occupancy,
                max_voxels,
            } => {
                let query = TerrainQuery {
                    center: center.map(|[x, y, z]| Vec3 { x, y, z }),
                    radius,
                    min_occupancy,
                    max_voxels,
                };
                let voxels = world::collect_terrain_voxels(
                    &self.memory,
                    &self.offsets,
                    self.data_model,
                    &query,
                )?;
                serde_json::to_value(voxels).map_err(|e| Error::Other(e.to_string()))
            }
            RequestCmd::PlanPath {
                start,
                goal,
                target,
                mode,
                cell_size,
                radius,
                bounds_pad,
                exclude,
                collider_group,
                include_terrain,
                include_hulls,
                debug_png,
                player_name,
                dynamic_window_ms,
                predict_horizon_s,
                allow_partial,
                allow_double_jump,
                water_level,
                max_window,
                blocked_points,
            } => {
                let parsed_mode = match mode.as_deref() {
                    Some(m) => NavMode::parse_str(m)?,
                    None => NavMode::Auto,
                };
                let mut options = PlanOptions {
                    mode: parsed_mode,
                    cell_size: cell_size.unwrap_or(2.0),
                    allow_partial,
                    allow_double_jump,
                    water_level,
                    max_window,
                    blocked_points: blocked_points
                        .into_iter()
                        .map(|[x, y, z]| Vec3 { x, y, z })
                        .collect(),
                    debug_png,
                    ..Default::default()
                };
                if let Some(h) = predict_horizon_s {
                    options.predict_horizon_s = h;
                }
                if let Some(bp) = bounds_pad {
                    options.bounds_pad = bp;
                }
                let req = LivePlanRequest {
                    start: start.map(|[x, y, z]| Vec3 { x, y, z }),
                    goal: goal.map(|[x, y, z]| Vec3 { x, y, z }),
                    target,
                    player_name,
                    radius: radius.unwrap_or(160.0),
                    exclude,
                    collider_group,
                    include_terrain,
                    include_hulls,
                    dynamic_window_ms,
                    options,
                };
                // Reuse fresh cached snapshot when compatible (zero extra RPM reads).
                let pname = req.player_name.clone().or_else(|| {
                    nav::resolve_local_player_name(&self.memory, &self.offsets, self.data_model)
                });
                let cpath = nav::resolve_character_path(
                    &self.memory,
                    &self.offsets,
                    self.data_model,
                    pname.as_deref(),
                );
                let resolved_start = match req.start {
                    Some(s) => Some(s),
                    None => cpath.as_deref().and_then(|cp| {
                        match props::get(
                            &self.memory,
                            &self.offsets,
                            self.data_model,
                            &format!("{cp}.HumanoidRootPart"),
                            "Position",
                        ) {
                            Ok(props::GetResult::Supported { value, .. }) => Some(Vec3 {
                                x: value["x"].as_f64()?,
                                y: value["y"].as_f64()?,
                                z: value["z"].as_f64()?,
                            }),
                            _ => None,
                        }
                    }),
                };
                let resolved_goal = match (&req.goal, &req.target) {
                    (Some(g), _) => Some(*g),
                    (None, Some(t)) => match props::get(
                        &self.memory,
                        &self.offsets,
                        self.data_model,
                        t,
                        "Position",
                    ) {
                        Ok(props::GetResult::Supported { value, .. }) => {
                            match (
                                value["x"].as_f64(),
                                value["y"].as_f64(),
                                value["z"].as_f64(),
                            ) {
                                (Some(x), Some(y), Some(z)) => Some(Vec3 { x, y, z }),
                                _ => None,
                            }
                        }
                        _ => None,
                    },
                    (None, None) => None,
                };

                let result = if let (Some(st), Some(gl)) = (resolved_start, resolved_goal) {
                    let cg = req
                        .collider_group
                        .or_else(|| {
                            let cp = cpath.as_deref()?;
                            match props::get(
                                &self.memory,
                                &self.offsets,
                                self.data_model,
                                &format!("{cp}.HumanoidRootPart"),
                                "CollisionGroupId",
                            ) {
                                Ok(props::GetResult::Supported { value, .. }) => {
                                    value.as_u64().map(|v| v as u8)
                                }
                                _ => None,
                            }
                        })
                        .unwrap_or(0);
                    let excl = req
                        .exclude
                        .clone()
                        .unwrap_or_else(|| cpath.clone().into_iter().collect());
                    let dist_h = (gl.x - st.x).hypot(gl.z - st.z);
                    let within_window =
                        dist_h <= req.options.max_window.unwrap_or(f64::INFINITY) * 0.75;
                    let (center, scan_radius) = match req.options.max_window {
                        Some(win) if dist_h > win * 0.75 => {
                            let (wc, _, _) = nav::sliding_window_bounds(st, gl, win);
                            (wc, win + 35.0)
                        }
                        _ => {
                            let c = Vec3 {
                                x: 0.5 * (st.x + gl.x),
                                y: 0.5 * (st.y + gl.y),
                                z: 0.5 * (st.z + gl.z),
                            };
                            let pad = req
                                .options
                                .bounds_pad
                                .max((dist_h * 0.35).clamp(32.0, 120.0));
                            let mut r = req.radius.max(0.5 * dist_h + pad + 20.0);
                            if (gl.y - st.y).abs() > req.options.jump_height {
                                r = r.max(280.0);
                            }
                            (c, r)
                        }
                    };

                    // Static anchored geometry is cached longer (4s / 40 studs) than moving scenes.
                    let cache_hit = req.dynamic_window_ms == 0
                        && self.cached_snapshot.as_ref().is_some_and(|cs| {
                            let (ttl, drift) = if cs.has_moving_parts {
                                (Duration::from_millis(400), 20.0)
                            } else {
                                (Duration::from_millis(4000), 40.0)
                            };
                            cs.matches(
                                center,
                                scan_radius,
                                &excl,
                                cg,
                                req.include_terrain,
                                req.include_hulls,
                                ttl,
                                drift,
                            )
                        });
                    if !cache_hit {
                        let query = PartsQuery {
                            root_path: None,
                            center: Some(center),
                            radius: Some(scan_radius),
                            max_parts: world::DEFAULT_MAX_PARTS,
                            exclude_prefixes: excl.clone(),
                            only_collidable: true,
                            collider_group: Some(cg),
                            include_hulls: req.include_hulls,
                        };
                        let cg_table = world::read_collision_groups(
                            &self.memory,
                            &self.offsets,
                            self.data_model,
                        )
                        .ok();
                        let mut parts = world::collect_parts(
                            &self.memory,
                            &self.offsets,
                            self.data_model,
                            &query,
                        )?;
                        self.motion_tracker.update(&mut parts, Instant::now());
                        if req.dynamic_window_ms > 0 && parts.iter().all(|p| p.velocity.is_none()) {
                            std::thread::sleep(Duration::from_millis(
                                req.dynamic_window_ms.min(500),
                            ));
                            parts = world::collect_parts(
                                &self.memory,
                                &self.offsets,
                                self.data_model,
                                &query,
                            )?;
                            self.motion_tracker.update(&mut parts, Instant::now());
                        }
                        let terrain = if req.include_terrain {
                            world::collect_terrain_voxels(
                                &self.memory,
                                &self.offsets,
                                self.data_model,
                                &TerrainQuery {
                                    center: Some(center),
                                    radius: Some(scan_radius),
                                    ..Default::default()
                                },
                            )
                            .unwrap_or_default()
                        } else {
                            Vec::new()
                        };
                        let has_moving_parts = parts
                            .iter()
                            .any(|p| !p.anchored || world::part_speed(p) >= 0.5);
                        self.cached_snapshot = Some(CachedSnapshot {
                            ts: Instant::now(),
                            center,
                            radius: scan_radius,
                            exclude: excl,
                            collider_group: cg,
                            include_terrain: req.include_terrain,
                            include_hulls: req.include_hulls,
                            parts,
                            terrain,
                            cg_table,
                            has_moving_parts,
                            physics_world: None,
                        });
                    }
                    let cs = self.cached_snapshot.as_ref().expect("just populated");
                    let mut plan = nav::plan_from_world(
                        st,
                        gl,
                        &cs.parts,
                        &cs.terrain,
                        Some(cs.collider_group),
                        cs.cg_table.as_ref(),
                        &req.options,
                    );
                    if (!plan.found || plan.partial) && cs.radius < 275.0 && within_window {
                        let wide_radius = 280.0_f64.max(scan_radius);
                        let wide_excl = cs.exclude.clone();
                        let wide_cg = cs.collider_group;
                        let query = PartsQuery {
                            root_path: None,
                            center: Some(center),
                            radius: Some(wide_radius),
                            max_parts: world::DEFAULT_MAX_PARTS,
                            exclude_prefixes: wide_excl.clone(),
                            only_collidable: true,
                            collider_group: Some(wide_cg),
                            include_hulls: req.include_hulls,
                        };
                        let cg_table = world::read_collision_groups(
                            &self.memory,
                            &self.offsets,
                            self.data_model,
                        )
                        .ok();
                        let mut parts = world::collect_parts(
                            &self.memory,
                            &self.offsets,
                            self.data_model,
                            &query,
                        )?;
                        self.motion_tracker.update(&mut parts, Instant::now());
                        let terrain = if req.include_terrain {
                            world::collect_terrain_voxels(
                                &self.memory,
                                &self.offsets,
                                self.data_model,
                                &TerrainQuery {
                                    center: Some(center),
                                    radius: Some(wide_radius),
                                    ..Default::default()
                                },
                            )
                            .unwrap_or_default()
                        } else {
                            Vec::new()
                        };
                        let has_moving_parts = parts
                            .iter()
                            .any(|p| !p.anchored || world::part_speed(p) >= 0.5);
                        self.cached_snapshot = Some(CachedSnapshot {
                            ts: Instant::now(),
                            center,
                            radius: wide_radius,
                            exclude: wide_excl,
                            collider_group: wide_cg,
                            include_terrain: req.include_terrain,
                            include_hulls: req.include_hulls,
                            parts,
                            terrain,
                            cg_table,
                            has_moving_parts,
                            physics_world: None,
                        });
                        let wide_cs = self.cached_snapshot.as_ref().expect("just populated");
                        plan = nav::plan_from_world(
                            st,
                            gl,
                            &wide_cs.parts,
                            &wide_cs.terrain,
                            Some(wide_cs.collider_group),
                            wide_cs.cg_table.as_ref(),
                            &req.options,
                        );
                    }
                    plan
                } else {
                    nav::plan_live_tracked(
                        &self.memory,
                        &self.offsets,
                        self.data_model,
                        &req,
                        &mut self.motion_tracker,
                    )?
                };
                serde_json::to_value(result).map_err(|e| Error::Other(e.to_string()))
            }
            RequestCmd::PredictMove {
                waypoint,
                horizon_s,
                walk_speed,
                radius,
                exclude,
                player_name,
                include_terrain,
                include_hulls,
            } => {
                let pname = player_name.or_else(|| {
                    nav::resolve_local_player_name(&self.memory, &self.offsets, self.data_model)
                });
                let cpath = nav::resolve_character_path(
                    &self.memory,
                    &self.offsets,
                    self.data_model,
                    pname.as_deref(),
                )
                .ok_or_else(|| Error::BadArguments {
                    message: "could not resolve local character for predict_move".into(),
                })?;

                let hrp_path = format!("{cpath}.HumanoidRootPart");
                let hrp_pos = match props::get(
                    &self.memory,
                    &self.offsets,
                    self.data_model,
                    &hrp_path,
                    "Position",
                )? {
                    props::GetResult::Supported { value, .. } => Vec3 {
                        x: value["x"].as_f64().unwrap_or(0.0),
                        y: value["y"].as_f64().unwrap_or(0.0),
                        z: value["z"].as_f64().unwrap_or(0.0),
                    },
                    _ => {
                        return Err(Error::Other(format!("{hrp_path}.Position not supported")));
                    }
                };

                let cam = project::read_camera(&self.memory, &self.offsets, self.data_model)?;
                let scan_radius = radius.unwrap_or(55.0).max(24.0);
                let now = Instant::now();
                let live_vel = match self.last_player_hrp {
                    Some((prev_pos, prev_t)) => {
                        let dt = now.duration_since(prev_t).as_secs_f64();
                        if (0.01..=0.5).contains(&dt) {
                            let vx = (hrp_pos.x - prev_pos.x) / dt;
                            let vy = (hrp_pos.y - prev_pos.y) / dt;
                            let vz = (hrp_pos.z - prev_pos.z) / dt;
                            let spd = (vx * vx + vy * vy + vz * vz).sqrt();
                            if spd.is_finite() && spd <= 150.0 {
                                Vec3 {
                                    x: vx,
                                    y: vy,
                                    z: vz,
                                }
                            } else {
                                Vec3 {
                                    x: 0.0,
                                    y: 0.0,
                                    z: 0.0,
                                }
                            }
                        } else {
                            Vec3 {
                                x: 0.0,
                                y: 0.0,
                                z: 0.0,
                            }
                        }
                    }
                    None => Vec3 {
                        x: 0.0,
                        y: 0.0,
                        z: 0.0,
                    },
                };
                self.last_player_hrp = Some((hrp_pos, now));

                let cg = match props::get(
                    &self.memory,
                    &self.offsets,
                    self.data_model,
                    &hrp_path,
                    "CollisionGroupId",
                ) {
                    Ok(props::GetResult::Supported { value, .. }) => {
                        value.as_u64().map(|v| v as u8)
                    }
                    _ => None,
                }
                .unwrap_or(0);
                let excl = exclude.unwrap_or_else(|| vec![cpath.clone()]);

                // Share CachedSnapshot with plan_path; refresh after 400ms or > 20 studs drift.
                let cache_hit = self.cached_snapshot.as_ref().is_some_and(|cs| {
                    cs.matches(
                        hrp_pos,
                        scan_radius,
                        &excl,
                        cg,
                        include_terrain,
                        include_hulls,
                        Duration::from_millis(400),
                        20.0,
                    )
                });
                if !cache_hit {
                    let query = PartsQuery {
                        root_path: None,
                        center: Some(hrp_pos),
                        radius: Some(scan_radius),
                        max_parts: world::DEFAULT_MAX_PARTS,
                        exclude_prefixes: excl.clone(),
                        only_collidable: true,
                        collider_group: Some(cg),
                        include_hulls,
                    };
                    let mut parts =
                        world::collect_parts(&self.memory, &self.offsets, self.data_model, &query)?;
                    self.motion_tracker.update(&mut parts, Instant::now());
                    let cg_table =
                        world::read_collision_groups(&self.memory, &self.offsets, self.data_model)
                            .ok();
                    let terrain = if include_terrain {
                        let tq = TerrainQuery {
                            center: Some(hrp_pos),
                            radius: Some(scan_radius),
                            min_occupancy: 0.05,
                            max_voxels: 16_000,
                        };
                        world::collect_terrain_voxels(
                            &self.memory,
                            &self.offsets,
                            self.data_model,
                            &tq,
                        )
                        .unwrap_or_default()
                    } else {
                        Vec::new()
                    };
                    let has_moving_parts = parts
                        .iter()
                        .any(|p| !p.anchored || world::part_speed(p) >= 0.5);
                    self.cached_snapshot = Some(CachedSnapshot {
                        ts: Instant::now(),
                        center: hrp_pos,
                        radius: scan_radius,
                        exclude: excl,
                        collider_group: cg,
                        include_terrain,
                        include_hulls,
                        parts,
                        terrain,
                        cg_table,
                        has_moving_parts,
                        physics_world: None,
                    });
                }

                let pw = self
                    .cached_snapshot
                    .as_mut()
                    .expect("just populated")
                    .ensure_physics_world();
                let hum_path = format!("{cpath}.Humanoid");
                let live_walk_speed = walk_speed
                    .or_else(|| {
                        match props::get(
                            &self.memory,
                            &self.offsets,
                            self.data_model,
                            &hum_path,
                            "WalkSpeed",
                        ) {
                            Ok(props::GetResult::Supported { value, .. }) => value.as_f64(),
                            _ => None,
                        }
                    })
                    .filter(|v| v.is_finite() && *v > 1.0)
                    .unwrap_or(16.0);
                let live_jump_power = match props::get(
                    &self.memory,
                    &self.offsets,
                    self.data_model,
                    &hum_path,
                    "JumpPower",
                ) {
                    Ok(props::GetResult::Supported { value, .. }) => value.as_f64(),
                    _ => None,
                }
                .filter(|v| v.is_finite() && *v > 1.0)
                .unwrap_or(50.0);
                let foot_offset = match props::get(
                    &self.memory,
                    &self.offsets,
                    self.data_model,
                    &hum_path,
                    "HipHeight",
                ) {
                    Ok(props::GetResult::Supported { value, .. }) => value.as_f64(),
                    _ => None,
                }
                .filter(|v| v.is_finite() && *v >= 0.5)
                .map(|h| (h + 1.0).clamp(1.5, 4.5))
                .unwrap_or(3.0);
                let cfg = CharacterPhysics {
                    walk_speed: live_walk_speed,
                    jump_power: live_jump_power,
                    ..Default::default()
                };
                let sim = SimState::from_hrp_in_world(hrp_pos, live_vel, foot_offset, pw);
                let wp = Vec3 {
                    x: waypoint[0],
                    y: waypoint[1],
                    z: waypoint[2],
                };
                let decision = physics::choose_best_action(
                    &sim,
                    wp,
                    cam.rotation,
                    pw,
                    &cfg,
                    horizon_s.unwrap_or(0.6),
                );
                serde_json::to_value(decision).map_err(|e| Error::Other(e.to_string()))
            }
            RequestCmd::Humanoids { root, only_alive } => {
                let list = world::collect_humanoids(
                    &self.memory,
                    &self.offsets,
                    self.data_model,
                    &root,
                    only_alive,
                )?;
                serde_json::to_value(list).map_err(|e| Error::Other(e.to_string()))
            }
            RequestCmd::Click {
                x,
                y,
                project: proj_path,
                button,
                hold_ms,
                jitter_ms,
                bg,
            } => {
                let use_bg = bg || self.force_bg;
                let btn = input::parse_mouse_button(&button)?;
                let (sx, sy) = self
                    .resolve_optional_point(x, y, proj_path, "click")?
                    .ok_or_else(|| Error::BadArguments {
                        message: "click requires either 'project' or both 'x' and 'y'".into(),
                    })?;
                let window = self.maybe_focus(use_bg)?;
                if use_bg {
                    input::bg_click(&window, btn, sx, sy, hold_ms, jitter_ms)?;
                } else {
                    input::click(btn, sx, sy, hold_ms, jitter_ms)?;
                }
                Ok(json!({ "x": sx, "y": sy, "button": button }))
            }
            RequestCmd::MouseDown {
                button,
                x,
                y,
                project: proj_path,
                bg,
            } => {
                let use_bg = bg || self.force_bg;
                let btn = input::parse_mouse_button(&button)?;
                let pos = self.resolve_optional_point(x, y, proj_path, "mouse_down")?;
                let window = self.maybe_focus(use_bg)?;
                if use_bg {
                    input::bg_mouse_down(&window, btn, pos)?;
                } else {
                    if let Some((sx, sy)) = pos {
                        input::hover_for_click(sx, sy)?;
                    }
                    input::mouse_down(btn)?;
                }
                let mut out = json!({ "ok": true, "button": button, "down": true });
                if let Some((sx, sy)) = pos {
                    out["x"] = json!(sx);
                    out["y"] = json!(sy);
                }
                Ok(out)
            }
            RequestCmd::MouseUp {
                button,
                x,
                y,
                project: proj_path,
                bg,
            } => {
                let use_bg = bg || self.force_bg;
                let btn = input::parse_mouse_button(&button)?;
                let pos = self.resolve_optional_point(x, y, proj_path, "mouse_up")?;
                let window = self.maybe_focus(use_bg)?;
                if use_bg {
                    input::bg_mouse_up(&window, btn, pos)?;
                } else {
                    if let Some((sx, sy)) = pos {
                        input::move_to(sx, sy)?;
                    }
                    input::mouse_up(btn)?;
                }
                let mut out = json!({ "ok": true, "button": button, "down": false });
                if let Some((sx, sy)) = pos {
                    out["x"] = json!(sx);
                    out["y"] = json!(sy);
                }
                Ok(out)
            }
            RequestCmd::Move { x, y, relative, bg } => {
                let use_bg = bg || self.force_bg;
                let window = self.maybe_focus(use_bg)?;
                if use_bg {
                    if relative {
                        return Err(Error::BadArguments {
                            message: "relative move is not supported in background mode".into(),
                        });
                    }
                    input::bg_move(&window, x, y)?;
                } else if relative {
                    input::move_rel(x, y)?;
                } else {
                    input::move_to(x, y)?;
                }
                Ok(json!({ "x": x, "y": y, "relative": relative }))
            }
            RequestCmd::Wheel { delta, bg } => {
                let use_bg = bg || self.force_bg;
                let window = self.maybe_focus(use_bg)?;
                if use_bg {
                    input::bg_wheel(&window, delta)?;
                } else {
                    input::wheel(delta)?;
                }
                Ok(json!({ "delta": delta }))
            }
            RequestCmd::Quit => Ok(json!({ "bye": true })),
        }
    }

    fn is_alive(&mut self) -> bool {
        self.memory.probe(self.attachment.module_base).is_ok()
            && datamodel::read_class(&self.memory, &self.offsets, self.data_model).is_ok()
    }

    fn reattach(&mut self) -> Result<()> {
        let fresh = Self::attach(
            self.pid_override,
            self.offsets_dir.clone(),
            self.focus,
            self.force_bg,
        )?;
        *self = fresh;
        Ok(())
    }
}

/// Serve NDJSON requests line-by-line until `quit` or EOF.
///
/// Automatically attempts one `reattach()` + retry if a command fails due to
/// a dead client handle (e.g. game rejoin mid-session).
pub fn serve_io<B: SessionBackend, R: BufRead, W: Write>(
    backend: &mut B,
    reader: R,
    mut writer: W,
) -> Result<()> {
    for line in reader.lines() {
        let line = line.map_err(|e| Error::Other(format!("stdin read error: {e}")))?;
        let trimmed = line.trim();
        if trimmed.is_empty() {
            continue;
        }
        let req: Request = match serde_json::from_str(trimmed) {
            Ok(req) => req,
            Err(e) => {
                let resp = Response::err(
                    None,
                    &Error::BadArguments {
                        message: format!("invalid request JSON: {e}"),
                    },
                );
                write_line(&mut writer, &resp)?;
                continue;
            }
        };

        let id = req.id;
        let is_quit = matches!(req.cmd, RequestCmd::Quit);
        if is_quit {
            write_line(&mut writer, &Response::ok(id, json!({ "bye": true })))?;
            break;
        }

        let is_reattach = matches!(req.cmd, RequestCmd::Reattach);
        let result = match backend.dispatch(req.cmd.clone()) {
            Ok(data) => Ok(data),
            Err(err) if !is_reattach && is_recoverable_error(&err) && !backend.is_alive() => {
                match backend.reattach() {
                    Ok(()) => backend.dispatch(req.cmd),
                    Err(_) => Err(err),
                }
            }
            Err(err) => Err(err),
        };

        let resp = match result {
            Ok(data) => Response::ok(id, data),
            Err(err) => Response::err(id, &err),
        };
        write_line(&mut writer, &resp)?;
    }
    Ok(())
}

fn is_recoverable_error(err: &Error) -> bool {
    matches!(
        err,
        Error::ReadFailed { .. } | Error::Win32 { .. } | Error::DataModelNotFound { .. }
    )
}

fn write_line<W: Write>(writer: &mut W, resp: &Response) -> Result<()> {
    let text = serde_json::to_string(resp).map_err(|e| Error::Other(e.to_string()))?;
    writeln!(writer, "{text}").map_err(|e| Error::Other(format!("stdout write error: {e}")))?;
    writer
        .flush()
        .map_err(|e| Error::Other(format!("stdout flush error: {e}")))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Cursor;

    struct MockBackend {
        alive: bool,
        fail_first_get: bool,
        reattach_calls: usize,
    }

    impl SessionBackend for MockBackend {
        fn dispatch(&mut self, cmd: RequestCmd) -> Result<Value> {
            match cmd {
                RequestCmd::Ping => Ok(json!({ "pid": 42 })),
                RequestCmd::Get { path, .. } => {
                    if self.fail_first_get {
                        self.fail_first_get = false;
                        self.alive = false;
                        return Err(Error::ReadFailed { addr: 0x1000 });
                    }
                    Ok(json!({ "path": path, "supported": true, "type": "number", "value": 99.5 }))
                }
                _ => Ok(json!({})),
            }
        }

        fn is_alive(&mut self) -> bool {
            self.alive
        }

        fn reattach(&mut self) -> Result<()> {
            self.reattach_calls += 1;
            self.alive = true;
            Ok(())
        }
    }

    #[test]
    fn parses_all_request_variants() {
        let samples = [
            r#"{"cmd":"ping"}"#,
            r#"{"cmd":"reattach"}"#,
            r#"{"cmd":"tree","path":"Workspace","depth":2,"max_children":64}"#,
            r#"{"cmd":"get","path":"Workspace.DistributedGameTime"}"#,
            r#"{"cmd":"get","path":"Workspace","property":"DistributedGameTime"}"#,
            r#"{"cmd":"exists","path":"Workspace.Baseplate"}"#,
            r#"{"cmd":"project","path":"Workspace.SpawnLocation"}"#,
            r#"{"cmd":"shot","out":"a.png","full_window":true}"#,
            r##"{"cmd":"vision_find","color":"#ff0000","tolerance":20,"min_px":10}"##,
            r#"{"cmd":"key","key":"W","hold_ms":200,"jitter_ms":50}"#,
            r#"{"cmd":"key_down","key":"W","bg":false}"#,
            r#"{"cmd":"key_up","key":"W","bg":true}"#,
            r#"{"cmd":"workspace_parts","root":"Workspace","center":[0,0,0],"radius":160,"max_parts":500,"exclude":["Workspace.Me"],"only_collidable":true,"collider_group":0,"include_hulls":false}"#,
            r#"{"cmd":"workspace_parts"}"#,
            r#"{"cmd":"collision_groups"}"#,
            r#"{"cmd":"terrain_voxels","center":[-50,6,-50],"radius":60,"min_occupancy":0.1,"max_voxels":5000}"#,
            r#"{"cmd":"terrain_voxels"}"#,
            r#"{"cmd":"plan_path","target":"Workspace.Fixtures.WedgePartFixture","mode":"auto"}"#,
            r#"{"cmd":"plan_path","start":[68,0,-72],"goal":[68,0,-58],"mode":"grid25d","cell_size":1.0,"include_terrain":false,"dynamic_window_ms":120,"predict_horizon_s":0.5}"#,
            r#"{"cmd":"plan_path","goal":[100,0,0],"mode":"navmesh3d","allow_partial":true,"allow_double_jump":true,"water_level":0.0,"max_window":140.0,"blocked_points":[[10,0,0],[15,0,2]]}"#,
            r#"{"cmd":"predict_move","waypoint":[10,20,30],"horizon_s":0.5}"#,
            r#"{"cmd":"humanoids","root":"Workspace.Enemies","only_alive":true}"#,
            r#"{"cmd":"click","x":-1800,"y":500,"button":"left"}"#,
            r#"{"cmd":"click","project":"Workspace.Part"}"#,
            r#"{"cmd":"mouse_down"}"#,
            r#"{"cmd":"mouse_down","button":"right","x":100,"y":200,"bg":false}"#,
            r#"{"cmd":"mouse_down","button":"left","project":"Workspace.Part","bg":true}"#,
            r#"{"cmd":"mouse_up"}"#,
            r#"{"cmd":"mouse_up","button":"middle","x":150,"y":250,"bg":true}"#,
            r#"{"cmd":"move","x":10,"y":-5,"relative":true}"#,
            r#"{"cmd":"wheel","delta":-120}"#,
            r#"{"cmd":"quit"}"#,
        ];
        for s in samples {
            let _: Request = serde_json::from_str(s).unwrap_or_else(|e| panic!("{s}: {e}"));
        }
    }

    #[test]
    fn serve_io_round_trip_bad_json_reattach_and_quit() {
        let input = [
            r#"{"id":1,"cmd":"ping"}"#,
            r#"not json"#,
            r#"{"id":2,"cmd":"get","path":"W.T"}"#,
            r#"{"id":3,"cmd":"quit"}"#,
            r#"{"id":4,"cmd":"ping"}"#, // ignored after quit
        ]
        .join("\n");
        let mut backend = MockBackend {
            alive: true,
            fail_first_get: true,
            reattach_calls: 0,
        };
        let mut out = Vec::new();
        serve_io(&mut backend, Cursor::new(input), &mut out).unwrap();

        let lines: Vec<Value> = String::from_utf8(out)
            .unwrap()
            .lines()
            .map(|l| serde_json::from_str(l).unwrap())
            .collect();
        assert_eq!(lines.len(), 4);
        assert_eq!(lines[0]["ok"], true);
        assert_eq!(lines[0]["id"], 1);
        assert_eq!(lines[0]["data"]["pid"], 42);

        assert_eq!(lines[1]["ok"], false);
        assert_eq!(lines[1]["code"], 4);

        // Recovered via reattach + retry.
        assert_eq!(backend.reattach_calls, 1);
        assert_eq!(lines[2]["ok"], true);
        assert_eq!(lines[2]["id"], 2);
        assert_eq!(lines[2]["data"]["value"], 99.5);

        assert_eq!(lines[3]["ok"], true);
        assert_eq!(lines[3]["data"]["bye"], true);
    }
}
