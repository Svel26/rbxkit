//! `rbx` — external Roblox observation & automation toolkit CLI.
//!
//! Exit codes (docs/DEVELOPMENT.md): `0` ok, `1` runtime, `2` attach,
//! `3` offsets, `4` bad arguments (clap usage errors).
//!
//! M0 surface: `rbx attach`, `rbx tree`. M1 adds `get`, `watch` and
//! `offsets update`; later milestones add `shot`, `vision`, `project`,
//! `input`, `run` (AGENTS.md).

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
use rbxkit_core::memory::Memory;
use rbxkit_core::offsets::{
    self as offsets_loader, DataModelSection, InstanceSection, OffsetFile, Offsets,
};
use rbxkit_core::props::{self, GetResult};
use rbxkit_core::time::{utc_now_rfc3339, Timer};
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
        /// Offset-file directory override (else $RBXKIT_OFFSETS_DIR, ./offsets, <exe>/offsets)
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
        /// Offset-file directory override (else $RBXKIT_OFFSETS_DIR, ./offsets, <exe>/offsets)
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
        /// Offset-file directory override (else $RBXKIT_OFFSETS_DIR, ./offsets, <exe>/offsets)
        #[arg(long)]
        offsets: Option<PathBuf>,
    },
    /// Manage offset files
    Offsets {
        #[command(subcommand)]
        command: OffsetsCommand,
    },
}

#[derive(Subcommand)]
enum OffsetsCommand {
    /// Fetch fresh offsets for a client version and merge them into
    /// offsets/<clientVersion>.json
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
    }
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
    let stop_worker = Arc::clone(&stop);

    // The worker owns the reads (Memory is Send); `attachment` stays on this
    // thread so the process handle lives until the worker is joined below.
    let worker = std::thread::spawn(move || {
        watch::run(&memory, &offsets, data_model, &options, &stop_worker, tx);
    });

    let deadline = duration.map(|secs| Instant::now() + Duration::from_secs(secs.max(1)));
    let mut status = Ok(());
    loop {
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
            // and re-check the deadline.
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
