# rbxkit

**External Roblox client inspection, telemetry, and research toolkit for humans and AI agents.**

Observe any running Roblox game, reconstruct the instance tree (Dex-style)
**without injection**, watch live game state, capture the screen, project both
3D world objects and 2D `PlayerGui` elements to screen coordinates, and act
with OS-level input — strictly read-only.

- ❌ No DLL injection
- ❌ No memory writes (`PROCESS_VM_READ` only)
- ❌ No executor required
- ✅ Full DataModel tree + property decoders (Dex-style, external)
- ✅ Live state watching (NDJSON events: property changes, instance add/remove, player join/leave)
- ✅ Computer vision (DXGI Desktop Duplication with `BitBlt` fallback, color blobs, NCC template matching)
- ✅ Memory-driven projection for 3D `BasePart`/`Model` (via camera CFrame) **and** 2D `GuiBase2D` (`PlayerGui`) buttons
- ✅ OS-level input (foreground scancode `SendInput` + background `PostMessage`)
- ✅ Zero-dependency **Python SDK** (`python/rbxkit.py`) over a persistent NDJSON `rbx session` bridge (sub-ms reads, 100+ fps DXGI, automatic re-attach)
- ✅ 3-tier **navigation** (`python/nav.py`): reactive WASD steering, 2.5D heightfield A* grid with debug PNG export, and 3D multi-level surface graph — backed by `BasePart.CanCollide` and fast `workspace_parts` batch snapshots

## Status

✅ **v0.1.0** — Core observation, perception, input, and Python scripting are
implemented and verified live against Roblox player client `version-52ce6b53b208434f`.
See [docs/ROADMAP.md](docs/ROADMAP.md) for milestone history and backlog items
(such as `rbx api` and pattern-scanner offset recovery).

## Quickstart

### Build

```powershell
cargo build --workspace --release
# binary: target\release\rbx.exe
```

### Run against an open Roblox game

```powershell
# 1. Confirm process, PID, client version, and window
.\target\release\rbx.exe attach

# 2. Explore the DataModel tree
.\target\release\rbx.exe tree --depth 2
.\target\release\rbx.exe tree --path Workspace --depth 1 --json > workspace.json

# 3. Read a property
.\target\release\rbx.exe get Workspace.DistributedGameTime --json

# 4. Project a 3D part or 2D PlayerGui button to screen coordinates
.\target\release\rbx.exe project Workspace.SpawnLocation --json

# 5. Capture a screenshot (DXGI with BitBlt fallback)
.\target\release\rbx.exe shot --out shot.png

# 6. Run a Python research/test script over persistent `rbx session`
python scripts/ui_watcher.py
```

## CLI surface

```text
rbx attach [--pid N] [--all] [--json]
rbx tree   [--pid N] [--path X] [--depth N] [--max-children N] [--json] [--offsets DIR]
rbx get    <PATH> [PROPERTY] [--pid N] [--json] [--offsets DIR]
rbx watch  [--paths ...] [--tree] [--hz N] [--duration S] [--ndjson] [--pid N] [--offsets DIR]
rbx project <PATH> [--pid N] [--json] [--offsets DIR]
rbx shot   [--window | --full-window] [--out FILE] [--bench N] [--pid N] [--json]
rbx vision find (--color #RRGGBB | --template FILE) [--tolerance N] [--min-px N] [--max-px N]
           [--threshold F] [--max-results N] [--image FILE] [--pid N] [--json]
rbx input  key <K> [--hold MS] [--jitter MS] [--bg] [--focus] [--pid N]
rbx input  click <X> <Y> [--button left|right|middle] [--hold MS] [--jitter MS] [--bg] [--focus] [--pid N]
rbx input  move <X> <Y> [--relative] [--bg] [--focus] [--pid N]
rbx input  wheel <DELTA> [--bg] [--focus] [--pid N]
rbx session [--pid N] [--offsets DIR] [--focus] [--bg]
rbx offsets update [--version VER] [--pid N] [--dry-run] [--offsets DIR]
```

*(Note: `rbx api` is planned post-v0.1 in the [roadmap backlog](docs/ROADMAP.md#backlog-post-v01-order-tbd).)*

### Exit codes

| Code | Meaning |
|---|---|
| `0` | Success |
| `1` | Runtime error |
| `2` | Attach failure (no process, multiple processes, denied, no window) |
| `3` | Offsets missing, malformed, or version mismatch |
| `4` | Bad arguments |

## Documentation

| Doc | Contents |
|---|---|
| [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) | Layers, module design, memory layout details, crate choices, data schemas, detection & risk analysis |
| [docs/DEVELOPMENT.md](docs/DEVELOPMENT.md) | Setup, build/test workflow, conventions, offset maintenance, debugging guide |
| [docs/ROADMAP.md](docs/ROADMAP.md) | Milestones M0–M4, acceptance criteria, risks, backlog |
| [AGENTS.md](AGENTS.md) | How AI agents should use the `rbx` CLI (workflows, scripting, troubleshooting) |
| [scripts/README.md](scripts/README.md) | Example Python scripts and `python/rbxkit.py` usage |

## Requirements

- Windows 10/11 (x64), Roblox player client (`RobloxPlayerBeta.exe`)
- Same elevation as the Roblox client (if Roblox runs elevated, run `rbx` elevated)
- Rust stable (MSVC toolchain) to build from source — see [DEVELOPMENT.md](docs/DEVELOPMENT.md)

## Disclaimer

Third-party client inspection and external input tools can violate Roblox's Terms
of Use; accounts can be restricted or banned. Even read-only (`PROCESS_VM_READ`)
handles and external processes are observable at the OS level, so use an alt or
dedicated test account if you care. See the *Detection & Risk Analysis* section of
[ARCHITECTURE.md](docs/ARCHITECTURE.md).

## License

[MIT](LICENSE)
