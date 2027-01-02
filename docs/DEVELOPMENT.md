# Development

How to set up, build, test, and extend rbxkit. Architecture rationale lives in
[ARCHITECTURE.md](ARCHITECTURE.md); milestone plan in [ROADMAP.md](ROADMAP.md).

---

## 1. Toolchain

- **Rust**: stable, `x86_64-pc-windows-msvc` (default on Windows with
  rustup). No nightly required.
- **Visual Studio Build Tools** (MSVC linker + Windows SDK) — required by the
  `windows` crate ecosystem.
- **git** for version control.
- **Optional**: OpenCV (only for the `vision-opencv` feature; skip it for
  normal development — the default build doesn't need it).
- **A Roblox game running** for any live testing (the spike and most manual
  verification).

Verify setup:

```powershell
rustc --version        # 1.75+ expected
cargo --version
```

---

## 2. Repository layout

```text
rbxkit/
├── Cargo.toml              # workspace manifest
├── README.md
├── AGENTS.md               # agent usage contract
├── docs/
│   ├── ARCHITECTURE.md     # this doc's companion: design source of truth
│   ├── DEVELOPMENT.md      # this file
│   └── ROADMAP.md          # milestones, acceptance criteria, backlog
├── crates/
│   ├── rbxkit-core/        # library: attach, memory, datamodel, props,
│   │                       #   offsets, watch, project, vision, input, session
│   │   └── src/
│   │       ├── attach.rs   # Win32 process/window/handle FFI (unsafe boundary)
│   │       ├── datamodel.rs# DataModel resolution + tree walk
│   │       ├── error.rs    # shared Error enum + exit-code mapping
│   │       ├── input.rs    # SendInput / PostMessage (unsafe boundary)
│   │       ├── memory/     # MemReader trait + RPM impl (unsafe boundary)
│   │       ├── offsets.rs  # offset file loading/lookup/merge
│   │       ├── project.rs  # 3D camera + 2D GuiBase2D projection
│   │       ├── props.rs    # property decoders
│   │       ├── session.rs  # persistent NDJSON bridge
│   │       ├── time.rs     # timing/RFC3339 helpers
│   │       ├── vision/     # DXGI/BitBlt capture (unsafe) + detection
│   │       └── watch.rs    # snapshot diff → NDJSON events
│   └── rbxkit-cli/         # `rbx` binary (clap subcommands)
├── offsets/                # <clientVersion>.json offset files (committed)
├── python/                 # zero-dependency Python client (`rbxkit.py`)
└── scripts/                # example Python research and test scripts
```

The workspace skeleton (Cargo.toml + empty crate stubs that compile) is
created as the first step of M0.

---

## 3. Build and run

```powershell
# build everything
cargo build --workspace

# run the CLI against a live game
cargo run -p rbxkit-cli -- attach
cargo run -p rbxkit-cli -- tree --depth 2

# release build (M4)
cargo build --workspace --release
```

During development, prefer `cargo run -p rbxkit-cli -- <cmd>` over
installing; add an alias if it gets tedious:

```powershell
# optional convenience (your profile)
function rbx { cargo run -p rbxkit-cli -- $args }
```

---

## 4. Conventions

### Code
- **`unsafe` is confined to the Win32 FFI boundary (`attach.rs` and
  `src/memory/`).** Everything above that boundary is safe Rust. Any new
  `unsafe` outside those modules needs a comment justifying it.
- **Read-only guarantee**: no function in the public API takes `&mut` to
  target memory or exposes a write path. The `MemReader` trait has no write
  method; keep it that way (see ARCHITECTURE.md §1).
- **Errors**: `thiserror` `Error` enum in `rbxkit-core`, reused directly in
  the CLI with structured exit codes (`0` ok, `1` runtime, `2` attach,
  `3` offsets, `4` bad arguments). Never `unwrap()`/`expect()` in library code
  paths that touch remote memory.
- **No hardcoded offsets anywhere in Rust.** All engine offsets load from
  `offsets/*.json` keyed by client version. (Property *decoding logic* is
  code; property *addresses/offsets* are data.)
- **JSON output stability**: anything under `--json` is a public contract for
  agents. Change schemas deliberately and bump a `schemaVersion` field when
  they change incompatibly.
- Formatting/lints: `rustfmt` + `clippy` (default warnings are fine; don't
  fight clippy pedantically, but don't `#[allow]` to silence real issues).

### Commits
- Conventional commits: `feat:`, `fix:`, `docs:`, `refactor:`, `test:`,
  `offsets:` (offset file updates get their own prefix).
- One milestone = tagged release (`v0.1.0-m0`, etc.) at M4+; until then,
  tags are optional.

### Testing against live games
- Live tests are gated behind the `live` cargo feature so `cargo test` on a
  machine without Roblox still passes. With a game running:
  `cargo test --features live` (workspace root) or
  `cargo test -p rbxkit-core --features live --test live -- --nocapture`.
  With the feature on, the tests fail loudly if no client is running.
- Keep a list of 2–3 test games (your own games are ideal — you can add
  instrumentation) and verify every datamodel/vision change against at least
  one of them. Record which games were used in the PR/commit notes.
  Used so far: Arsenal, Murder Mystery 2, Super Hero Tycoon.

---

## 5. Offset maintenance workflow

This is the single most common maintenance task. Roblox updates its client
roughly weekly; published offsets may lag.

1. **Detect**: `rbx attach` prints the client version. If `rbx tree` yields
   empty children or `unknown` names while attach succeeds → offsets are
   stale for that version.
2. **Update**: `rbx offsets update` (`--dry-run` to preview) fetches from
   offsets.imtheo.lol (primary) / the rbxoffsets verified tier (fallback),
   merges into `offsets/<clientVersion>.json` — existing entries are never
   overwritten (they may encode `Via` chains or live-verified values) — and
   prints a summary of added / kept / changed entries.
3. **Verify**: run the live smoke test (§6) on a test game.
4. **Commit** with prefix `offsets:`.
5. **If no published offsets exist yet** for the new client: fall back to the
   pattern scanner (M3+) to re-derive the critical offsets
   (`children_container`, `name`, `class_descriptor`, DataModel root chain), then
   file/flag the gap and use published sources once they catch up.

---

## 6. Smoke test (run after any memory-layer or offset change)

With a Roblox game open:

```text
1. rbx attach                  → process, PID, window, client version printed
2. rbx tree --depth 1          → DataModel with services (Workspace, Players,
                                Lighting, ...) and non-zero children counts
3. rbx get Players.<name>.UserId → your user id (note: Players.LocalPlayer awaits a live-verified Players-service offset)
4. rbx get Workspace.CurrentCamera.CFrame → plausible CFrame (numbers, not NaN)
5. rbx shot --window           → PNG matching the game window
6. rbx input key W --hold 200  → character walks (verify in game)
```

Steps 1–4 are automated by `crates/rbxkit-core/tests/live.rs` (gated behind
the `live` feature; needs a running game):

```text
cargo test --features live
```

The harness also covers watch detection (monotonic property change within
two poll intervals), the §5.2 unsupported shape, and CFrame orthonormality.
Steps 5–6 (`shot`, `input`) are automated at M2.

---

## 7. Debugging guide

| Symptom | Likely cause | What to do |
|---|---|---|
| `attach: process not found` | Game not running / process renamed | Check Task Manager; extend the process-name list in `attach.rs` |
| `attach: handle denied` | Roblox elevated, rbx not | Run the shell/rbx elevated |
| All names `unknown`, classes fine (or vice versa) | Name vs class-name offset wrong | Diff offsets file against the reference SDK layout; re-derive |
| Tree dumps, all children counts 0 | Children begin/end offset moved | Most common post-update break; `rbx offsets update` |
| Reads succeed but values look like garbage | Wrong pointer-chain step | Step through the chain manually in a debugger session; compare with `roblox-external-sdk` offsets.h |
| `MemError::ShortRead` on some addresses | Page not readable / address stale | Normal for speculative reads — callers must handle; not a bug if guarded |
| Vision finds nothing on a bright scene | Color tolerance too tight | Raise tolerance; prefer `rbx project` when the object is in the DataModel |
| Input does nothing in-game | Window unfocused or VK-vs-scancode issue | Focus Roblox; confirm input uses scancodes (ARCHITECTURE.md §3.8) |
| `--bg` clicks land but camera won't turn | PostMessage limitation (known) | Use foreground mode for camera work |
| Tool works, then stops working mid-session | Client self-update or game rejoin changed PID | Re-run `rbx attach`; `rbx session` automatically re-attaches on dead handles |

### Useful references while debugging memory layouts
- `FedoraV3/roblox-external-sdk` → `offsets.h`, `structs.h`, `memory.cpp`
- `lolct/RobloxMemoryAPI` → `robloxmemoryapi.py` (Python equivalent logic)
- offsets.imtheo.lol — current published offsets to diff against

---

## 8. Adding a property decoder (common task)

1. Find the class + property in a test game via Roblox Studio (or Dex if you
   have an executor handy for comparison).
2. Locate the field offset for the current client version (offsets source or
   pattern scan); add it to the relevant class section in
   `offsets/<version>.json`.
3. Implement the decoder in `crates/rbxkit-core/src/props.rs`:
   read via `MemReader`, decode to a JSON-friendly value, handle the
   "not present" case as `supported: false`.
4. Add a live test (gated) asserting the value against a known game state.
5. Update the property table in ARCHITECTURE.md §3.3.

---

## 9. Release process (M4)

1. `cargo build --release` → `target/release/rbx.exe`.
2. Smoke test (§6) with the release binary.
3. Tag `vX.Y.Z`; attach the binary + `offsets/` snapshot to a GitHub release
   (or distribute via your channel of choice).
4. Finalize LICENSE (MIT) and the README quickstart.