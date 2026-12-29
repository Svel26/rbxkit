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
use crate::project::{self, Vec3, Viewport};
use crate::props;
use crate::time::utc_now_rfc3339;
use crate::vision::{self, CaptureRect, Capturer};
use crate::world::{self, MotionTracker, PartsQuery, TerrainQuery};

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
        })
    }

    fn ensure_window(&mut self) -> Result<WindowInfo> {
        if let Some(window) = &self.attachment.window {
            return Ok(window.clone());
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
        let window = self.ensure_window()?;
        if !bg && self.focus && !attach::is_focused(&window) {
            attach::focus_window(&window)?;
            std::thread::sleep(Duration::from_millis(50));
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
            RequestCmd::Ping => Ok(self.info_json()),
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
                exclude,
                collider_group,
                include_terrain,
                include_hulls,
                debug_png,
                player_name,
                dynamic_window_ms,
                predict_horizon_s,
            } => {
                let parsed_mode = match mode.as_deref() {
                    Some(m) => NavMode::parse_str(m)?,
                    None => NavMode::Auto,
                };
                let mut options = PlanOptions {
                    mode: parsed_mode,
                    cell_size: cell_size.unwrap_or(2.0),
                    debug_png,
                    ..Default::default()
                };
                if let Some(h) = predict_horizon_s {
                    options.predict_horizon_s = h;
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
                let result = nav::plan_live_tracked(
                    &self.memory,
                    &self.offsets,
                    self.data_model,
                    &req,
                    &mut self.motion_tracker,
                )?;
                serde_json::to_value(result).map_err(|e| Error::Other(e.to_string()))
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
