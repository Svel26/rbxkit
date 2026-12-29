//! `rbx` — external Roblox observation & automation toolkit CLI.
//!
//! Exit codes (docs/DEVELOPMENT.md): `0` ok, `1` runtime, `2` attach,
//! `3` offsets, `4` bad arguments (clap usage errors).
//!
//! Subcommands: `attach`, `tree`, `get`, `watch`, `project`, `shot`, `vision`,
//! `input`, `session`, `offsets`. See `README.md` and `AGENTS.md`.

use std::io::{self, BufReader};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc;
use std::sync::Arc;
use std::time::{Duration, Instant};

use clap::{Parser, Subcommand};
use serde::Serialize;

use rbxkit_core::attach::{self, Attachment, WindowInfo};
use rbxkit_core::datamodel::{self, TreeOptions};
use rbxkit_core::error::{Error, Result};
use rbxkit_core::input;
use rbxkit_core::memory::Memory;
use rbxkit_core::nav::{self, LivePlanRequest, NavMode, PlanOptions};
use rbxkit_core::offsets::{
    self as offsets_loader, DataModelSection, InstanceSection, OffsetFile, Offsets,
};
use rbxkit_core::project::{self, Vec3, Viewport};
use rbxkit_core::props::{self, GetResult};
use rbxkit_core::session::{self, LiveSession};
use rbxkit_core::time::{utc_now_rfc3339, Timer};
use rbxkit_core::vision::{self, CaptureBackend, CaptureRect, Capturer};
use rbxkit_core::watch::{self, WatchEvent, WatchOptions, WatchSpec};

#[derive(Parser)]
#[command(
    name = "rbx",
    version,
    about = "External Roblox observation & automation toolkit (read-only, no injection)"
)]
struct Cli {
    #[command(subcommand)]
    command: Command,
}

#[derive(Subcommand)]
enum Command {
    /// Attach to the running Roblox client and report what we see
    Attach {
        /// Target a specific Roblox PID (default: the only one found)
        #[arg(long)]
        pid: Option<u32>,
        /// List every running Roblox process instead of attaching
        #[arg(long)]
        all: bool,
        /// Machine-readable output
        #[arg(long)]
        json: bool,
    },
    /// Dump the DataModel instance tree (Dex-style)
    Tree {
        /// Target a specific Roblox PID (default: the only one found)
        #[arg(long)]
        pid: Option<u32>,
        /// Maximum levels below the root (default: unlimited, node-capped)
        #[arg(long)]
        depth: Option<u32>,
        /// Drill into one branch instead of the whole tree, e.g. Workspace.Baseplate
        #[arg(long)]
        path: Option<String>,
        /// Maximum children dumped per instance (default 1024)
        #[arg(long)]
        max_children: Option<usize>,
        /// Machine-readable output (schema: docs/ARCHITECTURE.md §5.1)
        #[arg(long)]
        json: bool,
        /// Offset-file directory override (else `$RBXKIT_OFFSETS_DIR`, `./offsets`, `<exe>/offsets`)
        #[arg(long)]
        offsets: Option<PathBuf>,
    },
    /// Read one property of an instance (docs/ARCHITECTURE.md §3.3)
    ///
    /// Two syntaxes: `rbx get Workspace.Baseplate.Position` (split at the
    /// last dot) or `rbx get Workspace.Baseplate Position`.
    Get {
        /// Instance path + property, e.g. Workspace.Baseplate.Position — or
        /// the path and property as two separate arguments
        #[arg(num_args = 1..=2, value_names = ["PATH", "PROPERTY"])]
        args: Vec<String>,
        /// Target a specific Roblox PID (default: the only one found)
        #[arg(long)]
        pid: Option<u32>,
        /// Machine-readable output (schema: docs/ARCHITECTURE.md §5.2)
        #[arg(long)]
        json: bool,
        /// Offset-file directory override (else `$RBXKIT_OFFSETS_DIR`, `./offsets`, `<exe>/offsets`)
        #[arg(long)]
        offsets: Option<PathBuf>,
    },
    /// Watch live property changes (NDJSON event stream, §5.3)
    ///
    /// Each `--paths` entry is a `<path>.<property>` spec (the same syntax
    /// `rbx get` accepts) and may be repeated or comma-separated. Emits
    /// `property_changed` when a decoded value differs (numeric epsilon for
    /// floats). `--tree` additionally diffs the instance tree and the
    /// Players list for `instance_added`/`removed` and
    /// `player_joined`/`left` at 0.5 Hz.
    Watch {
        /// `<path>.<property>` specs to watch (repeatable, comma-separated)
        #[arg(long = "paths", value_delimiter = ',')]
        paths: Vec<String>,
        /// Also watch the tree + Players for add/remove/join/left events
        #[arg(long)]
        tree: bool,
        /// Property poll rate in Hz (default 4)
        #[arg(long, default_value_t = 4)]
        hz: u32,
        /// Stop after this many seconds (default: run until Ctrl-C)
        #[arg(long)]
        duration: Option<u64>,
        /// Target a specific Roblox PID (default: the only one found)
        #[arg(long)]
        pid: Option<u32>,
        /// Emit strict §5.3 NDJSON (one JSON object per line) instead of
        /// the human-readable one-line format
        #[arg(long)]
        ndjson: bool,
        /// Offset-file directory override (else `$RBXKIT_OFFSETS_DIR`, `./offsets`, `<exe>/offsets`)
        #[arg(long)]
        offsets: Option<PathBuf>,
    },
    /// Manage offset files
    Offsets {
        #[command(subcommand)]
        command: OffsetsCommand,
    },
    /// Project a DataModel instance's world position to screen coordinates (§3.7)
    Project {
        /// Instance path (e.g. Workspace.Baseplate or Players.Me.Character)
        path: String,
        /// Target a specific Roblox PID (default: the only one found)
        #[arg(long)]
        pid: Option<u32>,
        /// Machine-readable output
        #[arg(long)]
        json: bool,
        /// Offset-file directory override
        #[arg(long)]
        offsets: Option<PathBuf>,
    },
    /// Capture the Roblox window (DXGI with BitBlt fallback, §3.6)
    Shot {
        /// Capture the Roblox client area (default)
        #[arg(long, default_value_t = true)]
        window: bool,
        /// Capture the full outer window frame (including title bar/borders)
        #[arg(long)]
        full_window: bool,
        /// Output PNG path
        #[arg(long, default_value = "shot.png")]
        out: PathBuf,
        /// Benchmark N frames instead of saving a PNG
        #[arg(long)]
        bench: Option<u32>,
        /// Target a specific Roblox PID (default: the only one found)
        #[arg(long)]
        pid: Option<u32>,
        /// Machine-readable output
        #[arg(long)]
        json: bool,
    },
    /// Computer-vision detection primitives (§3.6)
    Vision {
        #[command(subcommand)]
        command: VisionCommand,
    },
    /// Send OS-level keyboard and mouse input (§3.8)
    Input {
        #[command(subcommand)]
        command: InputCommand,
    },
    /// Persistent NDJSON session bridge for Python / external scripts
    Session {
        /// Target a specific Roblox PID (default: the only one found)
        #[arg(long)]
        pid: Option<u32>,
        /// Offset-file directory override
        #[arg(long)]
        offsets: Option<PathBuf>,
        /// Activate the Roblox window before foreground input
        #[arg(long)]
        focus: bool,
        /// Force background PostMessage mode for all input actions
        #[arg(long)]
        bg: bool,
    },
    /// Navigation and path planning
    Nav {
        #[command(subcommand)]
        command: NavCommand,
    },
}

#[derive(Subcommand)]
enum NavCommand {
    /// Plan a path using the Rust 3-tier planner (no input sent)
    Plan {
        /// Optional goal world coordinates: X Y Z
        #[arg(num_args = 0..=3, allow_negative_numbers = true, value_names = ["X", "Y", "Z"])]
        coords: Vec<f64>,
        /// DataModel path whose .Position is the goal
        #[arg(long)]
        target: Option<String>,
        /// Optional start coordinate override ("x,y,z")
        #[arg(long, allow_hyphen_values = true)]
        start: Option<String>,
        /// Planner mode: auto, direct, grid25d, or surface3d
        #[arg(long, default_value = "auto")]
        mode: String,
        /// Grid / surface sample spacing in studs
        #[arg(long, default_value_t = 2.0)]
        cell_size: f64,
        /// World snapshot radius around start/goal midpoint
        #[arg(long, default_value_t = 160.0)]
        radius: f64,
        /// Skip decoding Workspace.Terrain SmoothGrid voxels
        #[arg(long)]
        no_terrain: bool,
        /// Optional Tier 2 debug PNG output path
        #[arg(long)]
        debug_png: Option<PathBuf>,
        /// Sleep this many ms between two snapshots to seed moving-part velocities
        #[arg(long, default_value_t = 0)]
        dynamic_window_ms: u64,
        /// Horizon in seconds for sweeping moving obstacles forward
        #[arg(long, default_value_t = 0.75)]
        predict_horizon: f64,
        /// Target a specific Roblox PID (default: the only one found)
        #[arg(long)]
        pid: Option<u32>,
        /// Offset-file directory override
        #[arg(long)]
        offsets: Option<PathBuf>,
        /// Machine-readable JSON output
        #[arg(long)]
        json: bool,
    },
}

#[derive(Subcommand)]
enum VisionCommand {
    /// Find matching color blobs or template occurrences
    Find {
        /// Hex color (#RRGGBB or RRGGBB)
        #[arg(long)]
        color: Option<String>,
        /// Path to a PNG template image (normalized cross-correlation)
        #[arg(long)]
        template: Option<PathBuf>,
        /// Per-channel tolerance for --color (0..255)
        #[arg(long, default_value_t = 10)]
        tolerance: u8,
        /// Minimum blob area in pixels for --color
        #[arg(long, default_value_t = 1)]
        min_px: usize,
        /// Maximum blob area in pixels for --color
        #[arg(long)]
        max_px: Option<usize>,
        /// Similarity threshold for --template (0..1)
        #[arg(long, default_value_t = 0.85)]
        threshold: f64,
        /// Maximum detections to return for --template
        #[arg(long, default_value_t = 10)]
        max_results: usize,
        /// Search an existing PNG file instead of capturing the live window
        #[arg(long)]
        image: Option<PathBuf>,
        /// Target a specific Roblox PID (default: the only one found)
        #[arg(long)]
        pid: Option<u32>,
        /// Machine-readable output
        #[arg(long)]
        json: bool,
    },
}

#[derive(Subcommand)]
enum InputCommand {
    /// Press and release a key (scancode SendInput or --bg PostMessage)
    Key {
        /// Key name (e.g. W, Space, Enter, F1, LShift, Up)
        key: String,
        /// Hold duration in milliseconds
        #[arg(long, default_value_t = 50)]
        hold: u64,
        /// Random extra delay in milliseconds (0..=jitter)
        #[arg(long, default_value_t = 0)]
        jitter: u64,
        /// Background PostMessage mode (keyboard usually works; camera look does not)
        #[arg(long)]
        bg: bool,
        /// Activate the Roblox window before sending foreground input
        #[arg(long)]
        focus: bool,
        /// Target a specific Roblox PID (default: the only one found)
        #[arg(long)]
        pid: Option<u32>,
    },
    /// Click at desktop coordinates (x, y)
    Click {
        #[arg(allow_hyphen_values = true)]
        x: i32,
        #[arg(allow_hyphen_values = true)]
        y: i32,
        /// Mouse button: left, right, or middle
        #[arg(long, default_value = "left")]
        button: String,
        /// Hold duration in milliseconds
        #[arg(long, default_value_t = 30)]
        hold: u64,
        /// Random extra delay in milliseconds (0..=jitter)
        #[arg(long, default_value_t = 0)]
        jitter: u64,
        /// Background PostMessage mode
        #[arg(long)]
        bg: bool,
        /// Activate the Roblox window before sending foreground input
        #[arg(long)]
        focus: bool,
        /// Target a specific Roblox PID (default: the only one found)
        #[arg(long)]
        pid: Option<u32>,
    },
    /// Press and hold a mouse button (optionally moving to (x, y) first)
    MouseDown {
        /// Mouse button: left, right, or middle
        #[arg(long, default_value = "left")]
        button: String,
        /// Optional desktop X coordinate
        #[arg(long, allow_hyphen_values = true, requires = "y")]
        x: Option<i32>,
        /// Optional desktop Y coordinate
        #[arg(long, allow_hyphen_values = true, requires = "x")]
        y: Option<i32>,
        /// Background PostMessage mode
        #[arg(long)]
        bg: bool,
        /// Activate the Roblox window before sending foreground input
        #[arg(long)]
        focus: bool,
        /// Target a specific Roblox PID (default: the only one found)
        #[arg(long)]
        pid: Option<u32>,
    },
    /// Release a mouse button (optionally moving to (x, y) first)
    MouseUp {
        /// Mouse button: left, right, or middle
        #[arg(long, default_value = "left")]
        button: String,
        /// Optional desktop X coordinate
        #[arg(long, allow_hyphen_values = true, requires = "y")]
        x: Option<i32>,
        /// Optional desktop Y coordinate
        #[arg(long, allow_hyphen_values = true, requires = "x")]
        y: Option<i32>,
        /// Background PostMessage mode
        #[arg(long)]
        bg: bool,
        /// Activate the Roblox window before sending foreground input
        #[arg(long)]
        focus: bool,
        /// Target a specific Roblox PID (default: the only one found)
        #[arg(long)]
        pid: Option<u32>,
    },
    /// Move the cursor to (x, y), or by a relative delta with --relative
    Move {
        #[arg(allow_hyphen_values = true)]
        x: i32,
        #[arg(allow_hyphen_values = true)]
        y: i32,
        /// Treat (x, y) as a relative delta (foreground SendInput only)
        #[arg(long)]
        relative: bool,
        /// Background PostMessage mode
        #[arg(long)]
        bg: bool,
        /// Activate the Roblox window before sending foreground input
        #[arg(long)]
        focus: bool,
        /// Target a specific Roblox PID (default: the only one found)
        #[arg(long)]
        pid: Option<u32>,
    },
    /// Scroll the mouse wheel (multiples of 120 = one notch)
    Wheel {
        #[arg(allow_hyphen_values = true)]
        delta: i32,
        /// Background PostMessage mode
        #[arg(long)]
        bg: bool,
        /// Activate the Roblox window before sending foreground input
        #[arg(long)]
        focus: bool,
        /// Target a specific Roblox PID (default: the only one found)
        #[arg(long)]
        pid: Option<u32>,
    },
}

#[derive(Subcommand)]
enum OffsetsCommand {
    /// Fetch fresh offsets for a client version and merge them into
    /// `offsets/<clientVersion>.json`
    ///
    /// Sources, in order: theo (`offsets.imtheo.lol`), then the rbxoffsets
    /// verified tier. Existing entries in the file's `properties` section
    /// are never overwritten — they may encode decoder access patterns
    /// (`Via` chains) or live-verified values the dumps don't carry. Dump
    /// entries are added only where the file has none yet.
    Update {
        /// Client version to update (default: the running client's)
        #[arg(long)]
        version: Option<String>,
        /// Target a specific Roblox PID (default: the only one found)
        #[arg(long)]
        pid: Option<u32>,
        /// Compute and report the merge without writing the file
        #[arg(long)]
        dry_run: bool,
        /// Offset-file directory to write to (default: where the file was
        /// found, else ./offsets)
        #[arg(long)]
        offsets: Option<PathBuf>,
    },
}

// ---- JSON output shapes (public contract for agents; see DEVELOPMENT.md §4) ----

#[derive(Serialize)]
#[serde(rename_all = "camelCase")]
struct AttachJson {
    pid: u32,
    process_path: String,
    client_version: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    client_display_version: Option<String>,
    module_base: String,
    access: &'static str,
    #[serde(skip_serializing_if = "Option::is_none")]
    window: Option<WindowJson>,
}

#[derive(Serialize)]
#[serde(rename_all = "camelCase")]
struct WindowJson {
    title: String,
    class_name: String,
    left: i32,
    top: i32,
    right: i32,
    bottom: i32,
    width: i32,
    height: i32,
}

#[derive(Serialize)]
#[serde(rename_all = "camelCase")]
struct ProcSummaryJson {
    pid: u32,
    #[serde(skip_serializing_if = "Option::is_none")]
    process_path: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    client_version: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    module_base: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    window: Option<WindowJson>,
}

/// `rbx tree --json` envelope (docs/ARCHITECTURE.md §5.1).
#[derive(Serialize)]
#[serde(rename_all = "camelCase")]
struct TreeJson {
    client_version: String,
    captured_at: String,
    duration_ms: u128,
    truncated: bool,
    root: datamodel::TreeNode,
}

fn main() {
    let cli = match Cli::try_parse() {
        Ok(cli) => cli,
        Err(err) => {
            // Help/version go to stdout with exit 0; usage errors to stderr
            // with exit 4 (docs: bad arguments = 4).
            let _ = err.print();
            std::process::exit(if err.use_stderr() { 4 } else { 0 });
        }
    };
    match run(cli) {
        Ok(()) => std::process::exit(0),
        Err(err) => {
            eprint_error_chain(&err);
            std::process::exit(err.exit_code());
        }
    }
}

fn eprint_error_chain(err: &Error) {
    eprintln!("rbx: {err}");
    let mut source = std::error::Error::source(err);
    while let Some(cause) = source {
        eprintln!("  caused by: {cause}");
        source = cause.source();
    }
}

fn run(cli: Cli) -> Result<()> {
    match cli.command {
        Command::Attach { pid, all, json } => cmd_attach(pid, all, json),
        Command::Tree {
            pid,
            depth,
            path,
            max_children,
            json,
            offsets,
        } => cmd_tree(pid, depth, path, max_children, json, offsets),
        Command::Get {
            args,
            pid,
            json,
            offsets,
        } => cmd_get(args, pid, json, offsets),
        Command::Watch {
            paths,
            tree,
            hz,
            duration,
            pid,
            ndjson,
            offsets,
        } => cmd_watch(paths, tree, hz, duration, pid, ndjson, offsets),
        Command::Offsets { command } => match command {
            OffsetsCommand::Update {
                version,
                pid,
                dry_run,
                offsets,
            } => cmd_offsets_update(version, pid, dry_run, offsets),
        },
        Command::Project {
            path,
            pid,
            json,
            offsets,
        } => cmd_project(path, pid, json, offsets),
        Command::Shot {
            window,
            full_window,
            out,
            bench,
            pid,
            json,
        } => cmd_shot(window, full_window, out, bench, pid, json),
        Command::Vision { command } => match command {
            VisionCommand::Find {
                color,
                template,
                tolerance,
                min_px,
                max_px,
                threshold,
                max_results,
                image,
                pid,
                json,
            } => cmd_vision_find(
                color,
                template,
                tolerance,
                min_px,
                max_px,
                threshold,
                max_results,
                image,
                pid,
                json,
            ),
        },
        Command::Input { command } => cmd_input(command),
        Command::Session {
            pid,
            offsets,
            focus,
            bg,
        } => cmd_session(pid, offsets, focus, bg),
        Command::Nav { command } => match command {
            NavCommand::Plan {
                coords,
                target,
                start,
                mode,
                cell_size,
                radius,
                no_terrain,
                debug_png,
                dynamic_window_ms,
                predict_horizon,
                pid,
                offsets,
                json,
            } => cmd_nav_plan(
                coords,
                target,
                start,
                mode,
                cell_size,
                radius,
                no_terrain,
                debug_png,
                dynamic_window_ms,
                predict_horizon,
                pid,
                offsets,
                json,
            ),
        },
    }
}

fn parse_vec3_csv(s: &str) -> Result<Vec3> {
    let parts: Vec<&str> = s.split(',').map(str::trim).collect();
    if parts.len() != 3 {
        return Err(Error::BadArguments {
            message: format!("expected 'x,y,z' for --start, got '{s}'"),
        });
    }
    let parse = |raw: &str| {
        raw.parse::<f64>().map_err(|_| Error::BadArguments {
            message: format!("invalid float '{raw}' in --start"),
        })
    };
    Ok(Vec3 {
        x: parse(parts[0])?,
        y: parse(parts[1])?,
        z: parse(parts[2])?,
    })
}

#[allow(clippy::too_many_arguments)]
fn cmd_nav_plan(
    coords: Vec<f64>,
    target: Option<String>,
    start: Option<String>,
    mode: String,
    cell_size: f64,
    radius: f64,
    no_terrain: bool,
    debug_png: Option<PathBuf>,
    dynamic_window_ms: u64,
    predict_horizon: f64,
    pid: Option<u32>,
    offsets_dir: Option<PathBuf>,
    json: bool,
) -> Result<()> {
    let goal = match (target.as_deref(), coords.len()) {
        (Some(_), 0) => None,
        (None, 3) => Some(Vec3 {
            x: coords[0],
            y: coords[1],
            z: coords[2],
        }),
        _ => {
            return Err(Error::BadArguments {
                message: "pass either --target <DataModelPath> or exactly three coordinates X Y Z"
                    .into(),
            });
        }
    };
    let start_vec = match start {
        Some(ref s) => Some(parse_vec3_csv(s)?),
        None => None,
    };
    let parsed_mode = NavMode::parse_str(&mode)?;

    let attachment = Attachment::attach(pid)?;
    let memory = Memory::new(attachment.handle());
    let offset_file = offsets_loader::load(offsets_dir.as_deref(), &attachment.client_version)?;
    let offsets = Offsets::from_file(&offset_file);
    let data_model = datamodel::find_data_model(&memory, &offsets, attachment.module_base)?;

    let req = LivePlanRequest {
        start: start_vec,
        goal,
        target,
        player_name: None,
        radius,
        exclude: None,
        collider_group: None,
        include_terrain: !no_terrain,
        include_hulls: true,
        dynamic_window_ms,
        options: PlanOptions {
            mode: parsed_mode,
            cell_size,
            predict_horizon_s: predict_horizon,
            debug_png,
            ..Default::default()
        },
    };
    let res = nav::plan_live(&memory, &offsets, data_model, &req)?;

    if json {
        print_json(&res)?;
    } else {
        println!(
            "mode={} found={} waypoints={} duration={:.2}ms parts={} voxels={} moving={}",
            res.mode,
            res.found,
            res.waypoints.len(),
            res.duration_ms,
            res.parts_count,
            res.voxels_count,
            res.moving_parts_count
        );
        for (i, wp) in res.waypoints.iter().enumerate() {
            let mut flags = Vec::new();
            if wp.jump {
                flags.push("jump".to_string());
            }
            if wp.climb {
                flags.push("climb".to_string());
            }
            if wp.swim {
                flags.push("swim".to_string());
            }
            if let Some(ref plat) = wp.platform {
                let short = plat.rsplit('.').next().unwrap_or(plat);
                flags.push(format!("platform={short}"));
            }
            let suffix = if flags.is_empty() {
                String::new()
            } else {
                format!(" [{}]", flags.join(","))
            };
            println!("  [{i:>2}] ({:.2}, {:.2}, {:.2}){suffix}", wp.x, wp.y, wp.z);
        }
    }
    Ok(())
}

// ---- rbx attach ----

fn cmd_attach(pid: Option<u32>, all: bool, json: bool) -> Result<()> {
    if all {
        let procs = attach::list_all()?;
        if json {
            let rows: Vec<ProcSummaryJson> = procs
                .iter()
                .map(|p| ProcSummaryJson {
                    pid: p.pid,
                    process_path: p.process_path.as_ref().map(|p| p.display().to_string()),
                    client_version: p.client_version.clone(),
                    module_base: p.module_base.map(|b| format!("0x{b:x}")),
                    window: p.window.as_ref().map(window_json),
                })
                .collect();
            print_json(&rows)?;
        } else if procs.is_empty() {
            println!("no Roblox processes found — launch a Roblox game first");
        } else {
            for proc in &procs {
                let window = proc
                    .window
                    .as_ref()
                    .map(|w| w.title.clone())
                    .unwrap_or_else(|| "(no window)".to_string());
                let version = proc.client_version.as_deref().unwrap_or("?");
                println!("{:>7}  {}  {}", proc.pid, version, window);
            }
        }
        return Ok(());
    }

    let attachment = Attachment::attach(pid)?;

    // Sanity probe: an opened handle that can't read is an elevation
    // mismatch in disguise — surface it as HandleDenied, not a later crash.
    let memory = Memory::new(attachment.handle());
    memory
        .probe(attachment.module_base)
        .map_err(|e| Error::HandleDenied {
            pid: attachment.pid,
            message: format!("handle opened but first read failed: {e}"),
        })?;

    // Best effort: enrich with the display version from the offset file.
    // Attach must NOT fail just because offsets are missing.
    let display_version = offsets_loader::load(None, &attachment.client_version)
        .ok()
        .and_then(|file| file.client_display_version);

    if json {
        let out = AttachJson {
            pid: attachment.pid,
            process_path: attachment.process_path.display().to_string(),
            client_version: attachment.client_version.clone(),
            client_display_version: display_version,
            module_base: format!("0x{:x}", attachment.module_base),
            access: "read-only",
            window: attachment.window.as_ref().map(window_json),
        };
        print_json(&out)?;
    } else {
        println!("pid              {}", attachment.pid);
        println!("process          {}", attachment.process_path.display());
        match display_version {
            Some(v) => println!("client version   {} ({v})", attachment.client_version),
            None => println!("client version   {}", attachment.client_version),
        }
        println!("module base      0x{:x}", attachment.module_base);
        match &attachment.window {
            Some(w) => println!(
                "window           \"{}\" [{}] {}x{}+{}+{}",
                w.title,
                w.class_name,
                w.width(),
                w.height(),
                w.left,
                w.top
            ),
            None => println!("window           (none visible)"),
        }
        println!("access           read-only (PROCESS_VM_READ)");
    }
    Ok(())
}

fn window_json(window: &WindowInfo) -> WindowJson {
    WindowJson {
        title: window.title.clone(),
        class_name: window.class_name.clone(),
        left: window.left,
        top: window.top,
        right: window.right,
        bottom: window.bottom,
        width: window.width(),
        height: window.height(),
    }
}

// ---- rbx tree ----

#[allow(clippy::too_many_arguments)]
fn cmd_tree(
    pid: Option<u32>,
    depth: Option<u32>,
    path: Option<String>,
    max_children: Option<usize>,
    json: bool,
    offsets_dir: Option<PathBuf>,
) -> Result<()> {
    let timer = Timer::start();
    let attachment = Attachment::attach(pid)?;
    let memory = Memory::new(attachment.handle());

    let offset_file = offsets_loader::load(offsets_dir.as_deref(), &attachment.client_version)?;
    let offsets = Offsets::from_file(&offset_file);

    let data_model = datamodel::find_data_model(&memory, &offsets, attachment.module_base)?;
    let root = match path.as_deref() {
        Some(path) if !path.is_empty() => {
            datamodel::resolve_path(&memory, &offsets, data_model, path)?
        }
        _ => data_model,
    };

    let options = TreeOptions {
        max_depth: depth,
        max_children: max_children.unwrap_or(datamodel::DEFAULT_MAX_CHILDREN),
        max_nodes: datamodel::DEFAULT_MAX_NODES,
    };
    let dump = datamodel::walk(&memory, &offsets, root, &options)?;
    let duration_ms = timer.elapsed_ms();

    if json {
        let envelope = TreeJson {
            client_version: attachment.client_version.clone(),
            captured_at: utc_now_rfc3339(),
            duration_ms,
            truncated: dump.truncated,
            root: dump.root,
        };
        print_json(&envelope)?;
    } else {
        print_tree(&dump.root);
        eprintln!(
            "-- {} node(s) in {} ms{}",
            dump.nodes,
            duration_ms,
            if dump.truncated { " (truncated)" } else { "" }
        );
    }
    Ok(())
}

/// Render the tree with box-drawing prefixes. Diagnostics inline:
/// `…` truncated, `(repeat)` already-dumped instance, `!` read error.
fn print_tree(root: &datamodel::TreeNode) {
    print_label(root, "");
    let children = &root.children;
    for (i, child) in children.iter().enumerate() {
        print_branch(child, "", i + 1 == children.len());
    }
}

fn print_branch(node: &datamodel::TreeNode, prefix: &str, is_last: bool) {
    let (branch, continuation) = if is_last {
        ("└── ", "    ")
    } else {
        ("├── ", "│   ")
    };
    print_label(node, &format!("{prefix}{branch}"));
    let child_prefix = format!("{prefix}{continuation}");
    let count = node.children.len();
    for (i, child) in node.children.iter().enumerate() {
        print_branch(child, &child_prefix, i + 1 == count);
    }
}

fn print_label(node: &datamodel::TreeNode, prefix: &str) {
    let label = if node.name.is_empty() || node.name == "?" {
        format!("({})", node.class)
    } else {
        format!("{} ({})", node.name, node.class)
    };
    let mut line = String::new();
    line.push_str(prefix);
    line.push_str(&label);
    if node.truncated == Some(true) {
        line.push_str(" …");
    }
    if node.repeat == Some(true) {
        line.push_str(" (repeat)");
    }
    if node.error.is_some() {
        line.push('!');
    }
    println!("{line}");
}

// ---- rbx get ----

fn cmd_get(
    args: Vec<String>,
    pid: Option<u32>,
    json: bool,
    offsets_dir: Option<PathBuf>,
) -> Result<()> {
    // Two syntaxes: `Workspace.Baseplate.Position` (split at the LAST dot) or
    // `Workspace.Baseplate Position`. Anything else is a bad argument (4).
    let (path, property) = match args.as_slice() {
        [path, property] => (path.clone(), property.clone()),
        [single] => match single.rsplit_once('.') {
            Some((path, property)) => (path.to_string(), property.to_string()),
            None => {
                return Err(Error::BadArguments {
                    message: format!(
                        "'{single}' has no property — use <path>.<property> \
                         (e.g. Workspace.Baseplate.Position) or pass the property \
                         as a second argument"
                    ),
                });
            }
        },
        _ => {
            return Err(Error::BadArguments {
                message: "expected 1 or 2 arguments (see `rbx get --help`)".to_string(),
            });
        }
    };

    let attachment = Attachment::attach(pid)?;
    let memory = Memory::new(attachment.handle());
    let offset_file = offsets_loader::load(offsets_dir.as_deref(), &attachment.client_version)?;
    let offsets = Offsets::from_file(&offset_file);
    let data_model = datamodel::find_data_model(&memory, &offsets, attachment.module_base)?;

    // `props::get` handles the path/property ambiguity itself: trailing path
    // segments that are instance-reference properties (CurrentCamera,
    // Character, ...) are walked as part of the property chain.
    let result = props::get(&memory, &offsets, data_model, &path, &property)?;

    if json {
        print_json(&result)?;
    } else {
        match &result {
            GetResult::Supported {
                path,
                property,
                r#type,
                value,
                ..
            } => println!("{path}.{property} = {type} {}", format_value(value)),
            GetResult::Unsupported {
                class, property, ..
            } => {
                println!("{class}.{property}: not supported on this client version");
            }
        }
    }
    Ok(())
}

/// Compact single-line rendering of a JSON value for human output.
fn format_value(value: &serde_json::Value) -> String {
    match value {
        serde_json::Value::Null => "null".to_string(),
        serde_json::Value::Bool(b) => b.to_string(),
        serde_json::Value::Number(n) => n.to_string(),
        serde_json::Value::String(s) => format!("{s:?}"),
        serde_json::Value::Array(items) => {
            let parts: Vec<String> = items.iter().map(format_value).collect();
            format!("[{}]", parts.join(", "))
        }
        serde_json::Value::Object(map) => {
            let parts: Vec<String> = map
                .iter()
                .map(|(key, value)| format!("{key}: {}", format_value(value)))
                .collect();
            format!("{{ {} }}", parts.join(", "))
        }
    }
}

fn print_json<T: Serialize>(value: &T) -> Result<()> {
    let text = serde_json::to_string_pretty(value).map_err(|e| Error::Other(e.to_string()))?;
    println!("{text}");
    Ok(())
}

// ---- rbx watch ----

#[allow(clippy::too_many_arguments)]
fn cmd_watch(
    paths: Vec<String>,
    tree: bool,
    hz: u32,
    duration: Option<u64>,
    pid: Option<u32>,
    ndjson: bool,
    offsets_dir: Option<PathBuf>,
) -> Result<()> {
    // Parse every `<path>.<property>` spec (clap already split on commas).
    let mut specs = Vec::with_capacity(paths.len());
    for spec in &paths {
        match WatchSpec::parse(spec) {
            Some(parsed) => specs.push(parsed),
            None => {
                return Err(Error::BadArguments {
                    message: format!(
                        "'{spec}' is not a <path>.<property> spec — e.g. \
                         Workspace.Baseplate.Position"
                    ),
                });
            }
        }
    }
    if specs.is_empty() && !tree {
        return Err(Error::BadArguments {
            message: "nothing to watch — pass --paths <path>.<property> and/or --tree".to_string(),
        });
    }
    if hz == 0 {
        return Err(Error::BadArguments {
            message: "--hz must be at least 1".to_string(),
        });
    }

    let attachment = Attachment::attach(pid)?;
    let memory = Memory::new(attachment.handle());
    let offset_file = offsets_loader::load(offsets_dir.as_deref(), &attachment.client_version)?;
    let offsets = Offsets::from_file(&offset_file);
    let data_model = datamodel::find_data_model(&memory, &offsets, attachment.module_base)?;

    let options = WatchOptions { specs, tree, hz };
    let (tx, rx) = mpsc::channel();
    let stop = Arc::new(AtomicBool::new(false));
    let _ = attach::install_ctrl_c_handler(Arc::clone(&stop));
    let stop_worker = Arc::clone(&stop);

    // `Memory` holds an `Arc<OwnedHandle>`, so the handle stays valid even on
    // the worker thread regardless of drop order.
    let worker = std::thread::spawn(move || {
        watch::run(&memory, &offsets, data_model, &options, &stop_worker, tx);
    });

    let deadline = duration.map(|secs| Instant::now() + Duration::from_secs(secs.max(1)));
    let mut status = Ok(());
    loop {
        if stop.load(Ordering::Relaxed) {
            break;
        }
        if let Some(deadline) = deadline {
            if Instant::now() >= deadline {
                break;
            }
        }
        match rx.recv_timeout(Duration::from_millis(100)) {
            Ok(event) => {
                if let Err(err) = print_watch_event(&event, ndjson) {
                    status = Err(err);
                    break;
                }
            }
            // Worker gone (shouldn't happen before `stop`) or timeout — loop
            // and re-check `stop` / the deadline.
            Err(mpsc::RecvTimeoutError::Disconnected) => break,
            Err(mpsc::RecvTimeoutError::Timeout) => continue,
        }
    }

    stop.store(true, Ordering::Relaxed);
    let _ = worker.join();
    status
}

/// Print one watch event: strict §5.3 NDJSON, or a human-readable line.
fn print_watch_event(event: &WatchEvent, ndjson: bool) -> Result<()> {
    if ndjson {
        let line = serde_json::to_string(event).map_err(|e| Error::Other(e.to_string()))?;
        println!("{line}");
        return Ok(());
    }
    match event {
        WatchEvent::PropertyChanged { ts, path, old, new } => {
            println!(
                "{ts}  {path}: {} -> {}",
                format_value(old),
                format_value(new)
            );
        }
        WatchEvent::InstanceAdded { ts, path, class } => {
            println!("{ts}  + {path} ({class})");
        }
        WatchEvent::InstanceRemoved { ts, path, class } => {
            println!("{ts}  - {path} ({class})");
        }
        WatchEvent::PlayerJoined { ts, name, user_id } => {
            println!("{ts}  player joined: {name} ({user_id})");
        }
        WatchEvent::PlayerLeft { ts, name, user_id } => {
            println!("{ts}  player left: {name} ({user_id})");
        }
    }
    Ok(())
}

// ---- rbx offsets update ----

/// theo first (the preferred source), then the rbxoffsets verified tier —
/// theo 404s for many recent clients, and its dumps are narrower.
const THEO_URL: &str = "https://offsets.imtheo.lol";
const RBXOFFSETS_URL: &str = "https://www.rbxoffsets.com/api/v1/windows/offsets";

fn cmd_offsets_update(
    version: Option<String>,
    pid: Option<u32>,
    dry_run: bool,
    offsets_dir: Option<PathBuf>,
) -> Result<()> {
    // 1. Resolve the client version (running client unless overridden).
    let client_version = match version {
        Some(version) => version,
        None => {
            let attachment = Attachment::attach(pid)?;
            attachment.client_version.clone()
        }
    };

    // 2. Resolve the target directory and the existing file.
    let target_dir = match offsets_dir {
        Some(dir) => dir,
        None => match offsets_loader::locate(None, &client_version) {
            Some(path) => path
                .parent()
                .unwrap_or(std::path::Path::new("."))
                .to_path_buf(),
            None => PathBuf::from("offsets"),
        },
    };
    let path = target_dir.join(format!("{client_version}.json"));
    let created = !path.is_file();
    let malformed = |message: String| Error::OffsetsMalformed {
        path: path.clone(),
        message,
    };

    // 3. Fetch: theo first, rbxoffsets verified fallback.
    let theo_url = format!("{THEO_URL}/{client_version}/offsets.json");
    let rbx_url = format!("{RBXOFFSETS_URL}/{client_version}/verified/offsets.json");
    let (source_url, body, theo_note) = match fetch_text(&theo_url) {
        Ok(body) => (theo_url, body, None),
        Err(theo_err) => match fetch_text(&rbx_url) {
            Ok(body) => (rbx_url, body, Some(theo_err)),
            Err(rbx_err) => {
                return Err(Error::Other(format!(
                    "both offset sources failed:\n  {theo_url}: {theo_err}\n  {rbx_url}: {rbx_err}"
                )))
            }
        },
    };

    // 4. Parse the dump, then merge it into the existing file (or build a
    //    fresh one when the version has no file yet).
    let dump = offsets_loader::parse_dump(&body, &source_url)?;
    let mut file = if created {
        OffsetFile {
            client_version: client_version.clone(),
            client_display_version: dump.client_display_version.clone(),
            platform: dump.platform.clone(),
            source: Some(source_url.clone()),
            retrieved_at: Some(today()),
            checksum: None,
            instance: InstanceSection {
                children_container: dump
                    .instance
                    .children_container
                    .ok_or_else(|| malformed("dump has no Instance.ChildrenStart".into()))?,
                name: dump
                    .instance
                    .name
                    .ok_or_else(|| malformed("dump has no Instance.NameContainer".into()))?,
                name_field: dump.instance.name_field.unwrap_or(0),
                class_descriptor: dump
                    .instance
                    .class_descriptor
                    .ok_or_else(|| malformed("dump has no Instance.ClassDescriptor".into()))?,
                class_name_field: dump.instance.class_name_field.unwrap_or(8),
                parent: dump.instance.parent,
            },
            datamodel: if dump.datamodel.is_empty() {
                None
            } else {
                Some(DataModelSection {
                    fake_data_model_pointer: dump.datamodel.fake_data_model_pointer,
                    fake_data_model_to_data_model: dump.datamodel.fake_data_model_to_data_model,
                    creator_id: dump.datamodel.creator_id,
                    game_id: dump.datamodel.game_id,
                    place_id: dump.datamodel.place_id,
                    place_version: dump.datamodel.place_version,
                })
            },
            properties: Default::default(),
            extra: Default::default(),
        }
    } else {
        let text = std::fs::read_to_string(&path).map_err(|e| malformed(e.to_string()))?;
        serde_json::from_str::<OffsetFile>(&text).map_err(|e| malformed(e.to_string()))?
    };
    let report = offsets_loader::merge(&mut file, &dump);

    // 5. Provenance refresh (the fetch happened, so record it).
    file.client_version = client_version.clone();
    file.source = Some(source_url.clone());
    file.retrieved_at = Some(today());
    if dump.client_display_version.is_some() {
        file.client_display_version = dump.client_display_version.clone();
    }
    if dump.platform.is_some() {
        file.platform = dump.platform.clone();
    }

    // 6. Summary.
    println!("rbx offsets update — {client_version}");
    println!("source:     {source_url}");
    if let Some(note) = &theo_note {
        println!("note:       theo failed ({note}); used the rbxoffsets fallback");
    }
    if created {
        println!(
            "properties: {} total (fresh file, all from dump)",
            report.total
        );
    } else {
        let instance_changes: Vec<&str> = report
            .changed_fields
            .iter()
            .filter(|field| field.starts_with("instance."))
            .map(String::as_str)
            .collect();
        let datamodel_changes: Vec<&str> = report
            .changed_fields
            .iter()
            .filter(|field| field.starts_with("datamodel."))
            .map(String::as_str)
            .collect();
        println!(
            "instance:   {}",
            if instance_changes.is_empty() {
                "unchanged".to_string()
            } else {
                instance_changes.join("; ")
            }
        );
        println!(
            "datamodel:  {}",
            if datamodel_changes.is_empty() {
                "unchanged".to_string()
            } else {
                datamodel_changes.join("; ")
            }
        );
        println!(
            "properties: {} total — {} added from dump, {} kept as-is (file encodings preserved)",
            report.total,
            report.added.len(),
            report.kept
        );
        if !report.added.is_empty() {
            let mut classes: Vec<&str> = report
                .added
                .iter()
                .map(|(class, _)| class.as_str())
                .collect();
            classes.sort_unstable();
            classes.dedup();
            let preview: Vec<&str> = classes.iter().copied().take(8).collect();
            let more = classes.len().saturating_sub(preview.len());
            let more = if more > 0 {
                format!(" (+{more} more)")
            } else {
                String::new()
            };
            println!("  new classes: {}{more}", preview.join(", "));
        }
    }
    if dry_run {
        println!("would write: {}", path.display());
        return Ok(());
    }

    // 7. Write.
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent).map_err(|e| Error::Other(e.to_string()))?;
    }
    let text = serde_json::to_string_pretty(&file).map_err(|e| Error::Other(e.to_string()))?;
    std::fs::write(&path, format!("{text}\n")).map_err(|e| Error::Other(e.to_string()))?;
    println!("wrote:      {}", path.display());
    Ok(())
}

/// GET `url`, returning the body on HTTP 2xx or a human-readable failure
/// description otherwise.
fn fetch_text(url: &str) -> std::result::Result<String, String> {
    let agent: ureq::Agent = ureq::Agent::config_builder()
        .timeout_global(Some(std::time::Duration::from_secs(20)))
        .build()
        .into();
    let describe = |error: ureq::Error| match error {
        ureq::Error::StatusCode(code) => format!("HTTP {code}"),
        other => format!("{other}"),
    };
    let mut response = agent.get(url).call().map_err(describe)?;
    response.body_mut().read_to_string().map_err(|e| match e {
        ureq::Error::StatusCode(code) => format!("HTTP {code}"),
        other => format!("{other}"),
    })
}

/// `YYYY-MM-DD` (UTC) for the `retrievedAt` provenance field.
fn today() -> String {
    utc_now_rfc3339().chars().take(10).collect()
}

// ---- rbx project ----

#[derive(Serialize)]
#[serde(rename_all = "camelCase")]
struct ProjectJson {
    path: String,
    visible: bool,
    in_front: bool,
    distance: f64,
    screen: project::Vec2,
    viewport: project::Vec2,
    world: project::Vec3,
    ndc: project::Vec2,
}

fn cmd_project(
    path: String,
    pid: Option<u32>,
    json: bool,
    offsets_dir: Option<PathBuf>,
) -> Result<()> {
    let attachment = Attachment::attach(pid)?;
    let window = attachment.window.as_ref().ok_or(Error::NoMainWindow {
        pid: attachment.pid,
    })?;
    let viewport = Viewport::from_window(window);

    let memory = Memory::new(attachment.handle());
    let offset_file = offsets_loader::load(offsets_dir.as_deref(), &attachment.client_version)?;
    let offsets = Offsets::from_file(&offset_file);
    let data_model = datamodel::find_data_model(&memory, &offsets, attachment.module_base)?;

    let proj = project::project_path(&memory, &offsets, data_model, &path, &viewport)?;
    if json {
        print_json(&ProjectJson {
            path,
            visible: proj.visible,
            in_front: proj.in_front,
            distance: proj.distance,
            screen: proj.screen,
            viewport: proj.viewport,
            world: proj.world,
            ndc: proj.ndc,
        })?;
    } else {
        println!(
            "{path}: visible={} in_front={} distance={:.2} screen=({:.1}, {:.1}) viewport=({:.1}, {:.1})",
            proj.visible,
            proj.in_front,
            proj.distance,
            proj.screen.x,
            proj.screen.y,
            proj.viewport.x,
            proj.viewport.y
        );
    }
    Ok(())
}

// ---- rbx shot ----

#[derive(Serialize)]
#[serde(rename_all = "camelCase")]
struct ShotJson {
    path: String,
    width: u32,
    height: u32,
    origin_x: i32,
    origin_y: i32,
    backend: CaptureBackend,
}

#[derive(Serialize)]
#[serde(rename_all = "camelCase")]
struct ShotBenchJson {
    frames: u32,
    elapsed_ms: u128,
    fps: f64,
    width: u32,
    height: u32,
    backend: CaptureBackend,
}

fn cmd_shot(
    _window_flag: bool,
    full_window: bool,
    out: PathBuf,
    bench: Option<u32>,
    pid: Option<u32>,
    json: bool,
) -> Result<()> {
    let attachment = Attachment::attach(pid)?;
    let window = attachment.window.as_ref().ok_or(Error::NoMainWindow {
        pid: attachment.pid,
    })?;
    let rect = if full_window {
        CaptureRect::from_window_outer(window)
    } else {
        CaptureRect::from_window_client(window)
    };

    if let Some(frames) = bench {
        if frames == 0 {
            return Err(Error::BadArguments {
                message: "--bench requires at least 1 frame".to_string(),
            });
        }
        let mut capturer = Capturer::new(rect);
        let timer = Timer::start();
        let mut last = None;
        for _ in 0..frames {
            last = Some(capturer.capture(rect)?);
        }
        let elapsed_ms = timer.elapsed_ms();
        let last = last.expect("frames >= 1");
        let fps = if elapsed_ms == 0 {
            f64::from(frames) * 1000.0
        } else {
            f64::from(frames) * 1000.0 / (elapsed_ms as f64)
        };
        if json {
            print_json(&ShotBenchJson {
                frames,
                elapsed_ms,
                fps,
                width: last.width,
                height: last.height,
                backend: last.backend,
            })?;
        } else {
            println!(
                "captured {frames} frames ({}x{}, {:?}) in {elapsed_ms} ms — {fps:.1} fps",
                last.width, last.height, last.backend
            );
        }
        return Ok(());
    }

    let frame = vision::capture_rect(rect)?;
    frame.save_png(&out)?;
    if json {
        print_json(&ShotJson {
            path: out.display().to_string(),
            width: frame.width,
            height: frame.height,
            origin_x: frame.origin_x,
            origin_y: frame.origin_y,
            backend: frame.backend,
        })?;
    } else {
        println!(
            "saved {} ({}x{}, {:?})",
            out.display(),
            frame.width,
            frame.height,
            frame.backend
        );
    }
    Ok(())
}

// ---- rbx vision find ----

#[derive(Serialize)]
#[serde(rename_all = "camelCase")]
struct VisionDetectionJson {
    x: u32,
    y: u32,
    width: u32,
    height: u32,
    cx: f64,
    cy: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    screen_x: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    screen_y: Option<f64>,
    area: usize,
    score: f64,
}

#[allow(clippy::too_many_arguments)]
fn cmd_vision_find(
    color: Option<String>,
    template: Option<PathBuf>,
    tolerance: u8,
    min_px: usize,
    max_px: Option<usize>,
    threshold: f64,
    max_results: usize,
    image_path: Option<PathBuf>,
    pid: Option<u32>,
    json: bool,
) -> Result<()> {
    if color.is_some() == template.is_some() {
        return Err(Error::BadArguments {
            message: "pass exactly one of --color or --template".to_string(),
        });
    }

    let (img, origin) = match image_path {
        Some(path) => {
            let loaded = vision::load_png(&path)?;
            (loaded, None)
        }
        None => {
            let attachment = Attachment::attach(pid)?;
            let window = attachment.window.as_ref().ok_or(Error::NoMainWindow {
                pid: attachment.pid,
            })?;
            let rect = CaptureRect::from_window_client(window);
            let frame = vision::capture_rect(rect)?;
            let img = frame.to_rgba_image()?;
            (img, Some((frame.origin_x, frame.origin_y)))
        }
    };

    let detections = if let Some(hex) = color {
        let rgb = vision::parse_hex_color(&hex)?;
        let cap = max_px.unwrap_or(usize::MAX);
        vision::find_color(&img, rgb, tolerance, min_px, cap)
    } else {
        let tpl_path = template.expect("checked mutually exclusive");
        let needle = vision::load_png(&tpl_path)?;
        vision::find_template(&img, &needle, threshold, max_results)?
    };

    let rows: Vec<VisionDetectionJson> = detections
        .into_iter()
        .map(|d| VisionDetectionJson {
            x: d.x,
            y: d.y,
            width: d.width,
            height: d.height,
            cx: d.cx,
            cy: d.cy,
            screen_x: origin.map(|(ox, _)| f64::from(ox) + d.cx),
            screen_y: origin.map(|(_, oy)| f64::from(oy) + d.cy),
            area: d.area,
            score: d.score,
        })
        .collect();

    if json {
        print_json(&rows)?;
    } else if rows.is_empty() {
        println!("no matches found");
    } else {
        for r in &rows {
            match (r.screen_x, r.screen_y) {
                (Some(sx), Some(sy)) => println!(
                    "box=({},{},{},{}) center=({:.1},{:.1}) screen=({:.1},{:.1}) area={} score={:.3}",
                    r.x, r.y, r.width, r.height, r.cx, r.cy, sx, sy, r.area, r.score
                ),
                _ => println!(
                    "box=({},{},{},{}) center=({:.1},{:.1}) area={} score={:.3}",
                    r.x, r.y, r.width, r.height, r.cx, r.cy, r.area, r.score
                ),
            }
        }
    }
    Ok(())
}

// ---- rbx input ----

fn prepare_window(pid: Option<u32>, bg: bool, focus: bool) -> Result<Option<WindowInfo>> {
    if bg {
        let attachment = Attachment::attach(pid)?;
        let window = attachment.window.ok_or(Error::NoMainWindow {
            pid: attachment.pid,
        })?;
        return Ok(Some(window));
    }
    match Attachment::attach(pid) {
        Ok(att) => {
            if let Some(window) = att.window {
                if !attach::is_focused(&window) {
                    if focus {
                        attach::focus_window(&window)?;
                        std::thread::sleep(Duration::from_millis(50));
                    } else {
                        eprintln!(
                            "warning: Roblox window is not focused (pass --focus to activate)"
                        );
                    }
                }
                return Ok(Some(window));
            }
            Ok(None)
        }
        Err(err) if focus => Err(err),
        Err(_) => Ok(None),
    }
}

fn cmd_input(command: InputCommand) -> Result<()> {
    match command {
        InputCommand::Key {
            key,
            hold,
            jitter,
            bg,
            focus,
            pid,
        } => {
            let spec = input::parse_key(&key)?;
            let window = prepare_window(pid, bg, focus)?;
            if bg {
                input::bg_key_press(
                    window.as_ref().expect("bg requires window"),
                    spec,
                    hold,
                    jitter,
                )
            } else {
                input::key_press(spec, hold, jitter)
            }
        }
        InputCommand::Click {
            x,
            y,
            button,
            hold,
            jitter,
            bg,
            focus,
            pid,
        } => {
            let btn = input::parse_mouse_button(&button)?;
            let window = prepare_window(pid, bg, focus)?;
            if bg {
                input::bg_click(
                    window.as_ref().expect("bg requires window"),
                    btn,
                    x,
                    y,
                    hold,
                    jitter,
                )
            } else {
                input::click(btn, x, y, hold, jitter)
            }
        }
        InputCommand::MouseDown {
            button,
            x,
            y,
            bg,
            focus,
            pid,
        } => {
            let btn = input::parse_mouse_button(&button)?;
            let pos = x.zip(y);
            let window = prepare_window(pid, bg, focus)?;
            if bg {
                input::bg_mouse_down(window.as_ref().expect("bg requires window"), btn, pos)
            } else {
                if let Some((sx, sy)) = pos {
                    input::move_to(sx, sy)?;
                    std::thread::sleep(Duration::from_millis(20));
                    input::move_rel(1, 0)?;
                    std::thread::sleep(Duration::from_millis(20));
                }
                input::mouse_down(btn)
            }
        }
        InputCommand::MouseUp {
            button,
            x,
            y,
            bg,
            focus,
            pid,
        } => {
            let btn = input::parse_mouse_button(&button)?;
            let pos = x.zip(y);
            let window = prepare_window(pid, bg, focus)?;
            if bg {
                input::bg_mouse_up(window.as_ref().expect("bg requires window"), btn, pos)
            } else {
                if let Some((sx, sy)) = pos {
                    input::move_to(sx, sy)?;
                }
                input::mouse_up(btn)
            }
        }
        InputCommand::Move {
            x,
            y,
            relative,
            bg,
            focus,
            pid,
        } => {
            if bg && relative {
                return Err(Error::BadArguments {
                    message: "--relative is not supported in --bg mode".to_string(),
                });
            }
            let window = prepare_window(pid, bg, focus)?;
            if bg {
                input::bg_move(window.as_ref().expect("bg requires window"), x, y)
            } else if relative {
                input::move_rel(x, y)
            } else {
                input::move_to(x, y)
            }
        }
        InputCommand::Wheel {
            delta,
            bg,
            focus,
            pid,
        } => {
            let window = prepare_window(pid, bg, focus)?;
            if bg {
                input::bg_wheel(window.as_ref().expect("bg requires window"), delta)
            } else {
                input::wheel(delta)
            }
        }
    }
}

// ---- rbx session ----

fn cmd_session(
    pid: Option<u32>,
    offsets_dir: Option<PathBuf>,
    focus: bool,
    bg: bool,
) -> Result<()> {
    let mut session = LiveSession::attach(pid, offsets_dir, focus, bg)?;
    let stdin = io::stdin();
    let stdout = io::stdout();
    session::serve_io(&mut session, BufReader::new(stdin.lock()), stdout.lock())
}
