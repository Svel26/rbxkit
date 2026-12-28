//! Declarative JSON recipe automation engine (docs/ARCHITECTURE.md §3.10, §5.4).
//!
//! Pure safe Rust over [`RecipeSession`] (with [`LiveSession`] bridging
//! `attach`, `memory`, `offsets`, `datamodel`, `props`, `project`, `vision`,
//! and `input`). Plain threads + `AtomicBool` stop flag; no async runtime.

use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize};
use serde_json::Value;

use crate::attach::{self, Attachment};
use crate::datamodel;
use crate::error::{Error, Result};
use crate::input;
use crate::memory::Memory;
use crate::offsets::{self, Offsets};
use crate::project::{self, Projection, Viewport};
use crate::props::{self, GetResult};
use crate::time::utc_now_rfc3339;
use crate::vision::{self, CaptureRect, Capturer, Detection};

const FLOAT_EPSILON: f64 = 1e-6;
const REATTACH_POLL: Duration = Duration::from_secs(1);

fn default_every_ms() -> u64 {
    500
}

fn default_reattach_timeout_ms() -> u64 {
    30_000
}

fn default_tolerance() -> u8 {
    15
}

fn default_min_px() -> usize {
    1
}

fn default_threshold() -> f64 {
    0.85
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

/// Top-level declarative recipe (docs/ARCHITECTURE.md §5.4).
#[derive(Debug, Clone, Deserialize, Serialize)]
pub struct Recipe {
    pub name: String,
    #[serde(default = "default_every_ms")]
    pub every_ms: u64,
    #[serde(default)]
    pub max_iterations: u64,
    #[serde(default = "default_reattach_timeout_ms")]
    pub reattach_timeout_ms: u64,
    pub steps: Vec<Step>,
}

impl Recipe {
    /// Load and validate a recipe JSON file.
    pub fn load(path: &Path) -> Result<Self> {
        let text = std::fs::read_to_string(path).map_err(|e| Error::BadArguments {
            message: format!("failed to read recipe '{}': {e}", path.display()),
        })?;
        let recipe: Recipe = serde_json::from_str(&text).map_err(|e| Error::BadArguments {
            message: format!("invalid recipe JSON '{}': {e}", path.display()),
        })?;
        recipe.validate()?;
        Ok(recipe)
    }

    /// Validate keys, buttons, hex colors, memory paths, and timing fields.
    pub fn validate(&self) -> Result<()> {
        let bad = |msg: String| Error::BadArguments { message: msg };
        if self.name.trim().is_empty() {
            return Err(bad("recipe 'name' must not be empty".into()));
        }
        if self.every_ms == 0 {
            return Err(bad("recipe 'every_ms' must be >= 1".into()));
        }
        if self.steps.is_empty() {
            return Err(bad("recipe 'steps' must not be empty".into()));
        }
        for step in &self.steps {
            if step.id.trim().is_empty() {
                return Err(bad("step 'id' must not be empty".into()));
            }
            if let Some(when) = &step.when {
                match when {
                    Condition::Memory { memory } => {
                        if memory.path.trim().is_empty() {
                            return Err(bad(format!(
                                "step '{}': memory.path must not be empty",
                                step.id
                            )));
                        }
                        if memory.has_value_check() && memory.path.rsplit_once('.').is_none() {
                            return Err(bad(format!(
                                "step '{}': memory.path '{}' must be <instance.path>.<property>",
                                step.id, memory.path
                            )));
                        }
                    }
                    Condition::Vision { vision } => {
                        if vision.color.is_some() == vision.template.is_some() {
                            return Err(bad(format!(
                                "step '{}': vision condition requires exactly one of 'color' or 'template'",
                                step.id
                            )));
                        }
                        if let Some(hex) = &vision.color {
                            vision::parse_hex_color(hex)?;
                        }
                    }
                    Condition::Time { time } => {
                        if time.elapsed_ms == 0 {
                            return Err(bad(format!(
                                "step '{}': time.elapsed_ms must be >= 1",
                                step.id
                            )));
                        }
                    }
                }
            }
            for action in step.then.as_slice() {
                if let Action::Input { input: inp } = action {
                    match inp {
                        InputAction::Key { key, .. } => {
                            input::parse_key(key)?;
                        }
                        InputAction::Click { click, button, .. } => {
                            input::parse_mouse_button(button)?;
                            if matches!(click, ClickTarget::Vision { vision: true })
                                && !matches!(step.when, Some(Condition::Vision { .. }))
                            {
                                return Err(bad(format!(
                                    "step '{}': click.vision requires a 'when.vision' condition on the same step",
                                    step.id
                                )));
                            }
                        }
                        InputAction::Move { .. } | InputAction::Wheel { .. } => {}
                    }
                }
            }
        }
        Ok(())
    }
}

/// One step in a [`Recipe`].
#[derive(Debug, Clone, Deserialize, Serialize)]
pub struct Step {
    pub id: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub when: Option<Condition>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub timeout_ms: Option<u64>,
    #[serde(default)]
    pub on_fail: OnFail,
    pub then: ActionList,
}

/// Action taken when a step times out or errors.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum OnFail {
    #[default]
    Continue,
    Stop,
    Fail,
}

/// Step trigger condition.
#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(untagged)]
pub enum Condition {
    Memory { memory: MemoryCondition },
    Vision { vision: VisionCondition },
    Time { time: TimeCondition },
}

/// Memory property or existence condition.
#[derive(Debug, Clone, Default, Deserialize, Serialize)]
pub struct MemoryCondition {
    pub path: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub eq: Option<Value>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ne: Option<Value>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lt: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lte: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gt: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gte: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub exists: Option<bool>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub changed: Option<bool>,
}

impl MemoryCondition {
    fn has_value_check(&self) -> bool {
        self.eq.is_some()
            || self.ne.is_some()
            || self.lt.is_some()
            || self.lte.is_some()
            || self.gt.is_some()
            || self.gte.is_some()
            || self.changed.is_some()
    }
}

/// Screen-vision detection condition.
#[derive(Debug, Clone, Deserialize, Serialize)]
pub struct VisionCondition {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub color: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub template: Option<PathBuf>,
    #[serde(default = "default_tolerance")]
    pub tolerance: u8,
    #[serde(default = "default_min_px")]
    pub min_px: usize,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_px: Option<usize>,
    #[serde(default = "default_threshold")]
    pub threshold: f64,
}

/// Periodic time condition (`elapsed_ms` since the step last fired).
#[derive(Debug, Clone, Deserialize, Serialize)]
pub struct TimeCondition {
    pub elapsed_ms: u64,
}

/// Single action or list of sequential actions.
#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(untagged)]
pub enum ActionList {
    One(Action),
    Many(Vec<Action>),
}

impl ActionList {
    pub fn as_slice(&self) -> &[Action] {
        match self {
            ActionList::One(a) => std::slice::from_ref(a),
            ActionList::Many(v) => v.as_slice(),
        }
    }
}

/// One action performed when a step triggers.
#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(untagged)]
pub enum Action {
    Input { input: InputAction },
    Wait { wait: WaitSpec },
    Log { log: String },
    Stop { stop: bool },
}

/// Wait duration in milliseconds, optionally with uniform random jitter.
#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(untagged)]
pub enum WaitSpec {
    Ms(u64),
    WithJitter {
        ms: u64,
        #[serde(default)]
        jitter_ms: u64,
    },
}

impl WaitSpec {
    fn duration(&self) -> Duration {
        match self {
            WaitSpec::Ms(ms) => Duration::from_millis(*ms),
            WaitSpec::WithJitter { ms, jitter_ms } => input::jitter_delay(*ms, *jitter_ms),
        }
    }
}

/// OS input action.
#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(untagged)]
pub enum InputAction {
    Key {
        key: String,
        #[serde(default = "default_key_hold_ms")]
        hold_ms: u64,
        #[serde(default)]
        jitter_ms: u64,
        #[serde(default)]
        bg: bool,
    },
    Click {
        click: ClickTarget,
        #[serde(default = "default_button")]
        button: String,
        #[serde(default = "default_click_hold_ms")]
        hold_ms: u64,
        #[serde(default)]
        jitter_ms: u64,
        #[serde(default)]
        bg: bool,
    },
    Move {
        #[serde(rename = "move")]
        move_to: MoveSpec,
    },
    Wheel {
        wheel: i32,
        #[serde(default)]
        bg: bool,
    },
}

impl InputAction {
    fn describe(&self) -> String {
        match self {
            InputAction::Key { key, hold_ms, .. } => format!("key {key} ({hold_ms}ms)"),
            InputAction::Click { click, button, .. } => match click {
                ClickTarget::Project { project } => format!("click {button} project:{project}"),
                ClickTarget::Coords { x, y } => format!("click {button} ({x},{y})"),
                ClickTarget::Vision { .. } => format!("click {button} vision"),
            },
            InputAction::Move { move_to } => format!(
                "move ({},{}{})",
                move_to.x,
                move_to.y,
                if move_to.relative { " rel" } else { "" }
            ),
            InputAction::Wheel { wheel, .. } => format!("wheel {wheel}"),
        }
    }
}

/// Click destination.
#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(untagged)]
pub enum ClickTarget {
    Project { project: String },
    Coords { x: i32, y: i32 },
    Vision { vision: bool },
}

/// Cursor move parameters.
#[derive(Debug, Clone, Deserialize, Serialize)]
pub struct MoveSpec {
    pub x: i32,
    pub y: i32,
    #[serde(default)]
    pub relative: bool,
    #[serde(default)]
    pub bg: bool,
}

/// Structured progress event emitted by [`run`].
#[derive(Debug, Clone, Serialize)]
#[serde(tag = "event", rename_all = "snake_case")]
pub enum RecipeEvent {
    Started {
        ts: String,
        name: String,
        steps: usize,
    },
    StepMatched {
        ts: String,
        iteration: u64,
        step: String,
    },
    StepAction {
        ts: String,
        iteration: u64,
        step: String,
        action: String,
        dry_run: bool,
    },
    StepTimeout {
        ts: String,
        iteration: u64,
        step: String,
        on_fail: OnFail,
    },
    StepError {
        ts: String,
        iteration: u64,
        step: String,
        error: String,
        on_fail: OnFail,
    },
    Log {
        ts: String,
        iteration: u64,
        step: String,
        message: String,
    },
    Reattaching {
        ts: String,
        reason: String,
    },
    Reattached {
        ts: String,
    },
    Stopped {
        ts: String,
        iterations: u64,
        reason: String,
    },
}

/// Runner configuration overrides.
#[derive(Debug, Clone, Default)]
pub struct RunOptions {
    pub max_iterations: Option<u64>,
    pub dry_run: bool,
}

/// Abstract environment used by [`run`] (implemented by [`LiveSession`] and unit-test mocks).
pub trait RecipeSession {
    fn read_memory(&mut self, path: &str, property: &str) -> Result<Option<Value>>;
    fn path_exists(&mut self, path: &str) -> Result<bool>;
    fn project(&mut self, path: &str) -> Result<Projection>;
    fn find_vision(&mut self, cond: &VisionCondition) -> Result<Vec<(Detection, i32, i32)>>;
    fn exec_input(
        &mut self,
        action: &InputAction,
        last_vision: Option<(i32, i32)>,
        dry_run: bool,
    ) -> Result<()>;
    fn is_alive(&mut self) -> bool;
    fn reattach(&mut self) -> Result<()>;
}

/// Live Roblox session implementing [`RecipeSession`] with re-attach recovery.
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
        })
    }

    fn ensure_window(&mut self) -> Result<attach::WindowInfo> {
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

    fn maybe_focus(&mut self, bg: bool) -> Result<Option<attach::WindowInfo>> {
        let window = self.ensure_window()?;
        if !bg && self.focus && !attach::is_focused(&window) {
            attach::focus_window(&window)?;
            std::thread::sleep(Duration::from_millis(50));
        }
        Ok(Some(window))
    }
}

impl RecipeSession for LiveSession {
    fn read_memory(&mut self, path: &str, property: &str) -> Result<Option<Value>> {
        match props::get(&self.memory, &self.offsets, self.data_model, path, property)? {
            GetResult::Supported { value, .. } => Ok(Some(value)),
            GetResult::Unsupported { .. } => Ok(None),
        }
    }

    fn path_exists(&mut self, path: &str) -> Result<bool> {
        match datamodel::resolve_path(&self.memory, &self.offsets, self.data_model, path) {
            Ok(_) => Ok(true),
            Err(Error::PathNotFound { .. }) => Ok(false),
            Err(err) => Err(err),
        }
    }

    fn project(&mut self, path: &str) -> Result<Projection> {
        let window = self.ensure_window()?;
        let viewport = Viewport::from_window(&window);
        project::project_path(
            &self.memory,
            &self.offsets,
            self.data_model,
            path,
            &viewport,
        )
    }

    fn find_vision(&mut self, cond: &VisionCondition) -> Result<Vec<(Detection, i32, i32)>> {
        let window = self.ensure_window()?;
        let rect = CaptureRect::from_window_client(&window);
        if self.capturer.is_none() {
            self.capturer = Some(Capturer::new(rect));
        }
        let frame = self
            .capturer
            .as_mut()
            .expect("just initialized")
            .capture(rect)?;
        let img = frame.to_rgba_image()?;
        let detections = if let Some(hex) = &cond.color {
            let rgb = vision::parse_hex_color(hex)?;
            let max_px = cond.max_px.unwrap_or(usize::MAX);
            vision::find_color(&img, rgb, cond.tolerance, cond.min_px, max_px)
        } else if let Some(tpl) = &cond.template {
            let needle = vision::load_png(tpl)?;
            vision::find_template(&img, &needle, cond.threshold, 10)?
        } else {
            return Err(Error::BadArguments {
                message: "vision condition needs 'color' or 'template'".into(),
            });
        };
        Ok(detections
            .into_iter()
            .map(|d| (d, frame.origin_x, frame.origin_y))
            .collect())
    }

    fn exec_input(
        &mut self,
        action: &InputAction,
        last_vision: Option<(i32, i32)>,
        dry_run: bool,
    ) -> Result<()> {
        if dry_run {
            return Ok(());
        }
        match action {
            InputAction::Key {
                key,
                hold_ms,
                jitter_ms,
                bg,
            } => {
                let use_bg = *bg || self.force_bg;
                let spec = input::parse_key(key)?;
                let window = self.maybe_focus(use_bg)?;
                if use_bg {
                    input::bg_key_press(
                        window.as_ref().expect("window present"),
                        spec,
                        *hold_ms,
                        *jitter_ms,
                    )
                } else {
                    input::key_press(spec, *hold_ms, *jitter_ms)
                }
            }
            InputAction::Click {
                click,
                button,
                hold_ms,
                jitter_ms,
                bg,
            } => {
                let use_bg = *bg || self.force_bg;
                let btn = input::parse_mouse_button(button)?;
                let (sx, sy) = match click {
                    ClickTarget::Project { project: path } => {
                        let proj = self.project(path)?;
                        if !proj.visible {
                            return Err(Error::Other(format!(
                                "projected target '{path}' is not visible on screen"
                            )));
                        }
                        (proj.screen.x.round() as i32, proj.screen.y.round() as i32)
                    }
                    ClickTarget::Coords { x, y } => (*x, *y),
                    ClickTarget::Vision { .. } => last_vision.ok_or_else(|| {
                        Error::Other("no vision detection available for click".into())
                    })?,
                };
                let window = self.maybe_focus(use_bg)?;
                if use_bg {
                    input::bg_click(
                        window.as_ref().expect("window present"),
                        btn,
                        sx,
                        sy,
                        *hold_ms,
                        *jitter_ms,
                    )
                } else {
                    input::click(btn, sx, sy, *hold_ms, *jitter_ms)
                }
            }
            InputAction::Move { move_to } => {
                let use_bg = move_to.bg || self.force_bg;
                let window = self.maybe_focus(use_bg)?;
                if use_bg {
                    if move_to.relative {
                        return Err(Error::BadArguments {
                            message: "relative move is not supported in background mode".into(),
                        });
                    }
                    input::bg_move(
                        window.as_ref().expect("window present"),
                        move_to.x,
                        move_to.y,
                    )
                } else if move_to.relative {
                    input::move_rel(move_to.x, move_to.y)
                } else {
                    input::move_to(move_to.x, move_to.y)
                }
            }
            InputAction::Wheel { wheel, bg } => {
                let use_bg = *bg || self.force_bg;
                let window = self.maybe_focus(use_bg)?;
                if use_bg {
                    input::bg_wheel(window.as_ref().expect("window present"), *wheel)
                } else {
                    input::wheel(*wheel)
                }
            }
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

/// Execute `recipe` against `session` until `stop` is set, `max_iterations`
/// completes, or a step triggers `stop` / `on_fail: fail`.
pub fn run<S: RecipeSession>(
    recipe: &Recipe,
    session: &mut S,
    opts: &RunOptions,
    stop: &AtomicBool,
    on_event: &mut dyn FnMut(RecipeEvent),
) -> Result<u64> {
    recipe.validate()?;
    let max_iter = opts.max_iterations.unwrap_or(recipe.max_iterations);
    let interval = Duration::from_millis(recipe.every_ms);
    let mut changed_baselines: HashMap<String, Value> = HashMap::new();
    let mut waiting_since: HashMap<String, Instant> = HashMap::new();
    let mut last_fired: HashMap<String, Instant> = HashMap::new();
    let start_instant = Instant::now();
    let mut iterations = 0u64;

    on_event(RecipeEvent::Started {
        ts: utc_now_rfc3339(),
        name: recipe.name.clone(),
        steps: recipe.steps.len(),
    });

    while !stop.load(Ordering::Relaxed) {
        if max_iter > 0 && iterations >= max_iter {
            on_event(RecipeEvent::Stopped {
                ts: utc_now_rfc3339(),
                iterations,
                reason: "max_iterations reached".into(),
            });
            return Ok(iterations);
        }
        iterations += 1;

        for step in &recipe.steps {
            if stop.load(Ordering::Relaxed) {
                break;
            }
            let eval = eval_condition(
                step,
                session,
                &mut changed_baselines,
                &last_fired,
                start_instant,
            );
            let (matched, vision_hit) = match eval {
                Ok(pair) => pair,
                Err(err) => {
                    if !session.is_alive() {
                        recover_session(recipe, session, stop, &err.to_string(), on_event)?;
                        if stop.load(Ordering::Relaxed) {
                            break;
                        }
                        continue;
                    }
                    on_event(RecipeEvent::StepError {
                        ts: utc_now_rfc3339(),
                        iteration: iterations,
                        step: step.id.clone(),
                        error: err.to_string(),
                        on_fail: step.on_fail,
                    });
                    match step.on_fail {
                        OnFail::Continue => continue,
                        OnFail::Stop => {
                            on_event(RecipeEvent::Stopped {
                                ts: utc_now_rfc3339(),
                                iterations,
                                reason: format!("step '{}' errored", step.id),
                            });
                            return Ok(iterations);
                        }
                        OnFail::Fail => return Err(err),
                    }
                }
            };

            if !matched {
                if let Some(timeout_ms) = step.timeout_ms {
                    let since = *waiting_since
                        .entry(step.id.clone())
                        .or_insert_with(Instant::now);
                    if since.elapsed() >= Duration::from_millis(timeout_ms) {
                        waiting_since.remove(&step.id);
                        on_event(RecipeEvent::StepTimeout {
                            ts: utc_now_rfc3339(),
                            iteration: iterations,
                            step: step.id.clone(),
                            on_fail: step.on_fail,
                        });
                        match step.on_fail {
                            OnFail::Continue => {}
                            OnFail::Stop => {
                                on_event(RecipeEvent::Stopped {
                                    ts: utc_now_rfc3339(),
                                    iterations,
                                    reason: format!("step '{}' timed out", step.id),
                                });
                                return Ok(iterations);
                            }
                            OnFail::Fail => {
                                return Err(Error::Other(format!(
                                    "step '{}' timed out after {timeout_ms} ms",
                                    step.id
                                )));
                            }
                        }
                    }
                }
                continue;
            }

            waiting_since.remove(&step.id);
            last_fired.insert(step.id.clone(), Instant::now());
            on_event(RecipeEvent::StepMatched {
                ts: utc_now_rfc3339(),
                iteration: iterations,
                step: step.id.clone(),
            });

            for action in step.then.as_slice() {
                if stop.load(Ordering::Relaxed) {
                    break;
                }
                match action {
                    Action::Input { input: inp } => {
                        on_event(RecipeEvent::StepAction {
                            ts: utc_now_rfc3339(),
                            iteration: iterations,
                            step: step.id.clone(),
                            action: inp.describe(),
                            dry_run: opts.dry_run,
                        });
                        if let Err(err) = session.exec_input(inp, vision_hit, opts.dry_run) {
                            if !session.is_alive() {
                                recover_session(recipe, session, stop, &err.to_string(), on_event)?;
                                break;
                            }
                            on_event(RecipeEvent::StepError {
                                ts: utc_now_rfc3339(),
                                iteration: iterations,
                                step: step.id.clone(),
                                error: err.to_string(),
                                on_fail: step.on_fail,
                            });
                            match step.on_fail {
                                OnFail::Continue => break,
                                OnFail::Stop => {
                                    on_event(RecipeEvent::Stopped {
                                        ts: utc_now_rfc3339(),
                                        iterations,
                                        reason: format!("step '{}' action failed", step.id),
                                    });
                                    return Ok(iterations);
                                }
                                OnFail::Fail => return Err(err),
                            }
                        }
                    }
                    Action::Wait { wait } => {
                        let dur = if opts.dry_run {
                            Duration::ZERO
                        } else {
                            wait.duration()
                        };
                        on_event(RecipeEvent::StepAction {
                            ts: utc_now_rfc3339(),
                            iteration: iterations,
                            step: step.id.clone(),
                            action: format!("wait {}ms", dur.as_millis()),
                            dry_run: opts.dry_run,
                        });
                        sleep_interruptible(dur, stop);
                    }
                    Action::Log { log } => {
                        on_event(RecipeEvent::Log {
                            ts: utc_now_rfc3339(),
                            iteration: iterations,
                            step: step.id.clone(),
                            message: log.clone(),
                        });
                    }
                    Action::Stop { stop: should_stop } => {
                        if *should_stop {
                            on_event(RecipeEvent::Stopped {
                                ts: utc_now_rfc3339(),
                                iterations,
                                reason: format!("step '{}' requested stop", step.id),
                            });
                            return Ok(iterations);
                        }
                    }
                }
            }
        }

        if max_iter == 0 || iterations < max_iter {
            sleep_interruptible(interval, stop);
        }
    }

    on_event(RecipeEvent::Stopped {
        ts: utc_now_rfc3339(),
        iterations,
        reason: "interrupted".into(),
    });
    Ok(iterations)
}

fn recover_session<S: RecipeSession>(
    recipe: &Recipe,
    session: &mut S,
    stop: &AtomicBool,
    reason: &str,
    on_event: &mut dyn FnMut(RecipeEvent),
) -> Result<()> {
    on_event(RecipeEvent::Reattaching {
        ts: utc_now_rfc3339(),
        reason: reason.to_string(),
    });
    let deadline = Instant::now() + Duration::from_millis(recipe.reattach_timeout_ms);
    while !stop.load(Ordering::Relaxed) {
        match session.reattach() {
            Ok(()) => {
                on_event(RecipeEvent::Reattached {
                    ts: utc_now_rfc3339(),
                });
                return Ok(());
            }
            Err(err) => {
                if Instant::now() >= deadline {
                    return Err(Error::Other(format!(
                        "re-attach timed out after {} ms (last error: {err})",
                        recipe.reattach_timeout_ms
                    )));
                }
                sleep_interruptible(REATTACH_POLL, stop);
            }
        }
    }
    Ok(())
}

fn sleep_interruptible(dur: Duration, stop: &AtomicBool) {
    let wake = Instant::now() + dur;
    while !stop.load(Ordering::Relaxed) {
        let now = Instant::now();
        if now >= wake {
            break;
        }
        let chunk = wake
            .saturating_duration_since(now)
            .min(Duration::from_millis(25));
        std::thread::sleep(chunk);
    }
}

fn eval_condition<S: RecipeSession>(
    step: &Step,
    session: &mut S,
    changed_baselines: &mut HashMap<String, Value>,
    last_fired: &HashMap<String, Instant>,
    start_instant: Instant,
) -> Result<(bool, Option<(i32, i32)>)> {
    let Some(cond) = &step.when else {
        return Ok((true, None));
    };
    match cond {
        Condition::Memory { memory } => {
            if let Some(want_exists) = memory.exists {
                let exists = session.path_exists(&memory.path)?;
                if exists != want_exists {
                    return Ok((false, None));
                }
                if !memory.has_value_check() {
                    return Ok((true, None));
                }
            }
            let (inst_path, prop) =
                memory
                    .path
                    .rsplit_once('.')
                    .ok_or_else(|| Error::BadArguments {
                        message: format!(
                            "memory.path '{}' must be <instance.path>.<property>",
                            memory.path
                        ),
                    })?;
            let Some(val) = session.read_memory(inst_path, prop)? else {
                return Ok((false, None));
            };
            let matched = eval_memory_ops(memory, &val, &step.id, changed_baselines);
            Ok((matched, None))
        }
        Condition::Vision { vision } => {
            let hits = session.find_vision(vision)?;
            if let Some((det, ox, oy)) = hits.first() {
                let sx = (f64::from(*ox) + det.cx).round() as i32;
                let sy = (f64::from(*oy) + det.cy).round() as i32;
                Ok((true, Some((sx, sy))))
            } else {
                Ok((false, None))
            }
        }
        Condition::Time { time } => {
            let base = last_fired.get(&step.id).copied().unwrap_or(start_instant);
            Ok((
                base.elapsed() >= Duration::from_millis(time.elapsed_ms),
                None,
            ))
        }
    }
}

fn eval_memory_ops(
    cond: &MemoryCondition,
    value: &Value,
    step_id: &str,
    baselines: &mut HashMap<String, Value>,
) -> bool {
    if let Some(want) = &cond.eq {
        if !values_equal(value, want) {
            return false;
        }
    }
    if let Some(want) = &cond.ne {
        if values_equal(value, want) {
            return false;
        }
    }
    if let Some(threshold) = cond.lt {
        if !value.as_f64().is_some_and(|v| v < threshold) {
            return false;
        }
    }
    if let Some(threshold) = cond.lte {
        if !value.as_f64().is_some_and(|v| v <= threshold) {
            return false;
        }
    }
    if let Some(threshold) = cond.gt {
        if !value.as_f64().is_some_and(|v| v > threshold) {
            return false;
        }
    }
    if let Some(threshold) = cond.gte {
        if !value.as_f64().is_some_and(|v| v >= threshold) {
            return false;
        }
    }
    if let Some(want_changed) = cond.changed {
        let prev = baselines.insert(step_id.to_string(), value.clone());
        let did_change = prev.is_some_and(|old| !values_equal(&old, value));
        if did_change != want_changed {
            return false;
        }
    }
    true
}

fn values_equal(a: &Value, b: &Value) -> bool {
    match (a, b) {
        (Value::Number(x), Value::Number(y)) => {
            if let (Some(xi), Some(yi)) = (x.as_i64(), y.as_i64()) {
                return xi == yi;
            }
            if let (Some(xu), Some(yu)) = (x.as_u64(), y.as_u64()) {
                return xu == yu;
            }
            (x.as_f64().unwrap_or_default() - y.as_f64().unwrap_or_default()).abs() <= FLOAT_EPSILON
        }
        (Value::Array(x), Value::Array(y)) => {
            x.len() == y.len() && x.iter().zip(y.iter()).all(|(l, r)| values_equal(l, r))
        }
        (Value::Object(x), Value::Object(y)) => {
            x.len() == y.len()
                && x.iter()
                    .all(|(k, v)| y.get(k).is_some_and(|yv| values_equal(v, yv)))
        }
        _ => a == b,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::project::{Vec2, Vec3};
    use serde_json::json;

    type RecordedAction = (String, Option<(i32, i32)>, bool);

    #[derive(Default)]
    struct MockSession {
        memory: HashMap<(String, String), Vec<Value>>,
        mem_idx: HashMap<(String, String), usize>,
        exists: HashMap<String, bool>,
        vision_hits: Vec<(Detection, i32, i32)>,
        actions: Vec<RecordedAction>,
        alive: bool,
        fail_next_reads: usize,
        reattach_calls: usize,
        reattach_succeed_on: usize,
    }

    impl MockSession {
        fn alive() -> Self {
            Self {
                alive: true,
                reattach_succeed_on: 1,
                ..Default::default()
            }
        }

        fn set_values(&mut self, path: &str, prop: &str, vals: Vec<Value>) {
            self.memory.insert((path.into(), prop.into()), vals);
        }
    }

    impl RecipeSession for MockSession {
        fn read_memory(&mut self, path: &str, property: &str) -> Result<Option<Value>> {
            if self.fail_next_reads > 0 {
                self.fail_next_reads -= 1;
                self.alive = false;
                return Err(Error::ReadFailed { addr: 0x1000 });
            }
            let key = (path.to_string(), property.to_string());
            let Some(vals) = self.memory.get(&key) else {
                return Ok(None);
            };
            let idx = self.mem_idx.entry(key).or_insert(0);
            let val = vals[(*idx).min(vals.len() - 1)].clone();
            *idx += 1;
            Ok(Some(val))
        }

        fn path_exists(&mut self, path: &str) -> Result<bool> {
            Ok(*self.exists.get(path).unwrap_or(&false))
        }

        fn project(&mut self, _path: &str) -> Result<Projection> {
            Ok(Projection {
                visible: true,
                in_front: true,
                distance: 10.0,
                screen: Vec2 { x: 100.0, y: 200.0 },
                viewport: Vec2 { x: 100.0, y: 200.0 },
                world: Vec3 {
                    x: 1.0,
                    y: 2.0,
                    z: 3.0,
                },
                ndc: Vec2 { x: 0.0, y: 0.0 },
            })
        }

        fn find_vision(&mut self, _cond: &VisionCondition) -> Result<Vec<(Detection, i32, i32)>> {
            Ok(self.vision_hits.clone())
        }

        fn exec_input(
            &mut self,
            action: &InputAction,
            last_vision: Option<(i32, i32)>,
            dry_run: bool,
        ) -> Result<()> {
            self.actions.push((action.describe(), last_vision, dry_run));
            Ok(())
        }

        fn is_alive(&mut self) -> bool {
            self.alive
        }

        fn reattach(&mut self) -> Result<()> {
            self.reattach_calls += 1;
            if self.reattach_calls >= self.reattach_succeed_on {
                self.alive = true;
                Ok(())
            } else {
                Err(Error::NoProcess)
            }
        }
    }

    #[test]
    fn parses_architecture_section_5_4_sample() {
        let sample = r##"{
            "name": "auto-farm",
            "every_ms": 500,
            "max_iterations": 0,
            "steps": [
                {
                    "id": "attack",
                    "when": { "memory": { "path": "Workspace.Mob.Humanoid.Health", "lt": 100 } },
                    "timeout_ms": 5000,
                    "on_fail": "continue",
                    "then": { "input": { "click": { "project": "Workspace.Mob" } } }
                },
                {
                    "id": "interact",
                    "when": { "vision": { "color": "#ff0000", "min_px": 50, "tolerance": 20 } },
                    "then": { "input": { "key": "E", "hold_ms": 100 } }
                }
            ]
        }"##;
        let recipe: Recipe = serde_json::from_str(sample).unwrap();
        recipe.validate().unwrap();
        assert_eq!(recipe.name, "auto-farm");
        assert_eq!(recipe.steps.len(), 2);
    }

    #[test]
    fn committed_example_recipes_parse_and_validate() {
        let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../recipes");
        let mut count = 0;
        for entry in std::fs::read_dir(&dir).unwrap() {
            let path = entry.unwrap().path();
            if path.extension().and_then(|s| s.to_str()) == Some("json") {
                Recipe::load(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
                count += 1;
            }
        }
        assert!(
            count >= 3,
            "expected at least 3 example recipes, found {count}"
        );
    }

    #[test]
    fn memory_operators_and_changed_baseline() {
        let mut base = HashMap::new();
        let make = |eq, ne, lt, lte, gt, gte, changed| MemoryCondition {
            path: "A.B".into(),
            eq,
            ne,
            lt,
            lte,
            gt,
            gte,
            exists: None,
            changed,
        };
        assert!(eval_memory_ops(
            &make(Some(json!(10)), None, None, None, None, None, None),
            &json!(10.0),
            "s1",
            &mut base
        ));
        assert!(eval_memory_ops(
            &make(
                None,
                Some(json!(5)),
                Some(11.0),
                Some(10.0),
                Some(9.0),
                Some(10.0),
                None
            ),
            &json!(10.0),
            "s2",
            &mut base
        ));
        // changed: baseline establishment returns false, subsequent change returns true.
        let chg = make(None, None, None, None, None, None, Some(true));
        assert!(!eval_memory_ops(&chg, &json!(100.0), "s3", &mut base));
        assert!(!eval_memory_ops(&chg, &json!(100.0), "s3", &mut base));
        assert!(eval_memory_ops(&chg, &json!(75.0), "s3", &mut base));
    }

    #[test]
    fn vision_condition_clicks_top_detection_screen_coords() {
        let recipe: Recipe = serde_json::from_str(
            r##"{
                "name": "vis-click",
                "every_ms": 5,
                "max_iterations": 1,
                "steps": [{
                    "id": "click-red",
                    "when": { "vision": { "color": "#ff0000", "min_px": 10 } },
                    "then": { "input": { "click": { "vision": true } } }
                }]
            }"##,
        )
        .unwrap();
        let mut session = MockSession::alive();
        session.vision_hits.push((
            Detection {
                x: 20,
                y: 30,
                width: 40,
                height: 20,
                cx: 40.0,
                cy: 40.0,
                area: 800,
                score: 1.0,
            },
            -1920,
            23,
        ));
        let stop = AtomicBool::new(false);
        let mut events = Vec::new();
        run(
            &recipe,
            &mut session,
            &RunOptions::default(),
            &stop,
            &mut |e| events.push(e),
        )
        .unwrap();
        assert_eq!(session.actions.len(), 1);
        assert_eq!(session.actions[0].1, Some((-1880, 63)));
    }

    #[test]
    fn timeout_branches_on_fail_continue_stop_and_fail() {
        let mk = |on_fail: &str| -> Recipe {
            serde_json::from_str(&format!(
                r#"{{
                    "name": "timeout-test",
                    "every_ms": 5,
                    "max_iterations": 10,
                    "steps": [{{
                        "id": "wait-hp",
                        "when": {{ "memory": {{ "path": "W.P.Health", "lt": 10 }} }},
                        "timeout_ms": 1,
                        "on_fail": "{on_fail}",
                        "then": {{ "log": "hit" }}
                    }}]
                }}"#
            ))
            .unwrap()
        };
        let stop = AtomicBool::new(false);

        let mut s_cont = MockSession::alive();
        s_cont.set_values("W.P", "Health", vec![json!(100.0)]);
        let mut ev = Vec::new();
        let iters = run(
            &mk("continue"),
            &mut s_cont,
            &RunOptions::default(),
            &stop,
            &mut |e| ev.push(e),
        )
        .unwrap();
        assert_eq!(iters, 10);
        assert!(ev
            .iter()
            .any(|e| matches!(e, RecipeEvent::StepTimeout { .. })));

        let mut s_stop = MockSession::alive();
        s_stop.set_values("W.P", "Health", vec![json!(100.0)]);
        let iters = run(
            &mk("stop"),
            &mut s_stop,
            &RunOptions::default(),
            &stop,
            &mut |_| {},
        )
        .unwrap();
        assert!(iters < 10);

        let mut s_fail = MockSession::alive();
        s_fail.set_values("W.P", "Health", vec![json!(100.0)]);
        assert!(run(
            &mk("fail"),
            &mut s_fail,
            &RunOptions::default(),
            &stop,
            &mut |_| {}
        )
        .is_err());
    }

    #[test]
    fn reattaches_when_session_dies_mid_run() {
        let recipe: Recipe = serde_json::from_str(
            r#"{
                "name": "rejoin",
                "every_ms": 5,
                "max_iterations": 3,
                "reattach_timeout_ms": 5000,
                "steps": [{
                    "id": "check",
                    "when": { "memory": { "path": "W.P.Health", "lt": 100 } },
                    "then": { "log": "damaged" }
                }]
            }"#,
        )
        .unwrap();
        let mut session = MockSession::alive();
        session.fail_next_reads = 1;
        session.set_values("W.P", "Health", vec![json!(50.0)]);
        let stop = AtomicBool::new(false);
        let mut events = Vec::new();
        run(
            &recipe,
            &mut session,
            &RunOptions::default(),
            &stop,
            &mut |e| events.push(e),
        )
        .unwrap();
        assert_eq!(session.reattach_calls, 1);
        assert!(events
            .iter()
            .any(|e| matches!(e, RecipeEvent::Reattaching { .. })));
        assert!(events
            .iter()
            .any(|e| matches!(e, RecipeEvent::Reattached { .. })));
        assert!(events.iter().any(|e| matches!(e, RecipeEvent::Log { .. })));
    }
}
