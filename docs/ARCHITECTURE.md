# Architecture

This document is the source of truth for how rbxkit works. It is written
docs-first: implementation (starting at M0) must conform to this, and any
deviation must update this file in the same change.

---

## 1. Goals and non-goals

### Goals
1. **Full external observation** of any running Roblox game: the complete
   instance tree with properties — the equivalent of what Dex Explorer shows —
   without injecting anything into the client.
2. **Live state awareness**: detect changes (property writes by the game,
   players joining/leaving, instances appearing) as an event stream.
3. **Perception beyond the DataModel**: screen capture and computer vision for
   things memory can't see (HUDs, effects, other renderers).
4. **Action via OS-level input only**: `SendInput` (foreground) and
   `PostMessage` (background). No code inside the process.
5. **Agent-friendly**: a single CLI with predictable JSON output, plus a
   persistent NDJSON session bridge (`rbx session`) and zero-dependency Python
   SDK (`python/rbxkit.py`).

### Non-goals
- **No memory writes.** Not in v1, not as an escape hatch. (Revisit only if a
  concrete use case demands it and risk analysis says it's appropriate.)
- **No Lua execution.** We don't need an executor; we read state and act via
  input.
- **No raw heap dumping as the primary mode.** "Memory mapping" means the
  *structured* instance tree + decoded properties. Raw byte/AOB scanning exists
  only as a maintenance tool (offset recovery) and an optional bonus command.
- **No server-side features.** We observe/act on one client at a time.
  (Roblox Open Cloud metadata is read-only auxiliary data.)
- **Cross-platform is out of scope.** Windows x64 only (the Roblox player is
  a Windows process; the memory layout knowledge is Windows-specific).

### Hard constraints imposed by the environment
- Roblox client = `RobloxPlayerBeta.exe`, 64-bit, protected by Hyperion/Byfron.
- We must not allocate memory in the target, create threads in it, or write to
  it. `OpenProcess` with `PROCESS_VM_READ` only.
- If the Roblox client runs elevated, our process must be elevated too, or
  every read fails silently at the API level.

---

## 2. System overview

```
┌─────────────────────────────────────────────────────────────────────┐
│                          rbx CLI (`rbx`)                            │
│   attach · tree · get · watch · shot · vision · project · input    │
│   session · offsets                                                 │
└──────────────┬──────────────────────────────────────────────────────┘
               │
┌──────────────▼──────────────────────────────────────────────────────┐
│                         rbxkit-core (library)                       │
│                                                                     │
│  ┌─────────┐  ┌─────────┐  ┌───────────┐  ┌──────────────────────┐  │
│  │ attach  │─▶│ memory  │─▶│ datamodel │─▶│ watch (diff engine)  │  │
│  │ (win32) │  │ (RPM)   │  │ (tree +   │  │ → NDJSON events      │  │
│  └─────────┘  └────┬────┘  │  props)   │  └──────────────────────┘  │
│                    │       └───────────┘                             │
│  ┌─────────┐       │       ┌───────────┐  ┌──────────────────────┐  │
│  │ offsets │───────┘       │ vision    │  │ input (SendInput /   │  │
│  │ (JSON,  │  (pointer     │ (DXGI +   │  │ PostMessage)         │  │
│  │ per-ver)│   chains)     │ CV)       │  └──────────────────────┘  │
│  └─────────┘               └───────────┘                            │
│                                    │                                 │
│  ┌─────────┐               ┌───────▼───────┐                        │
│  │ gameapi │               │ session       │                        │
│  │(backlog)│               │ (NDJSON stdio)│                        │
│  └─────────┘               └───────────────┘                        │
└─────────────────────────────────────────────────────────────────────┘
               │ ReadProcessMemory        │ SendInput/PostMessage
┌──────────────▼──────────────┐  ┌────────▼─────────────────────────┐
│ RobloxPlayerBeta.exe (64b)  │  │ Windows input queue / HWND msgs  │
│  (read-only observations)   │  │ (Roblox window focused or not)   │
└─────────────────────────────┘  └──────────────────────────────────┘
```

Dependency direction is strictly one-way:

```
cli → session → { datamodel, props, world, project, vision, input }
datamodel → memory → attach
world → { datamodel, props, memory }
watch → datamodel
offsets → (loaded by) memory
gameapi → (backlog, independent HTTP only)
```

---

## 3. Module design

### 3.1 `attach`
- Enumerate processes for `RobloxPlayerBeta.exe` (and `RobloxPlayer.exe`
  fallback); if multiple, pick the one with a visible main window and report
  all candidates.
- `OpenProcess(PROCESS_VM_READ, false, pid)` — **VM_READ only**, never
  `PROCESS_ALL_ACCESS` (smaller right = less suspicious, and it enforces the
  read-only guarantee at the OS level).
- Locate the main window (`EnumWindows` + visibility/owner checks), record its
  rect for vision cropping and input targeting.
- Read the client version (PE file version info) — this selects the offset
  file.
- Failure modes are explicit: `ProcessNotFound`, `HandleDenied` (→ elevation
  problem), `NoMainWindow`.

### 3.2 `memory`
Together with `attach`, this module forms the crate's Win32 FFI `unsafe`
boundary. Everything above it is safe Rust over `Result`/`Option`.

- `read<T>(addr) -> Result<T>` for `u8/u16/u32/u64/i32/f32/f64/pointer`.
- **Batched reads**: pointer-chain resolution coalesces adjacent reads where
  possible; a small LRU cache (keyed by address) absorbs repeated reads during
  tree walks.
- **Roblox SSO string decoding** (MSVC `std::string`, from the
  `roblox-external-sdk` reference):
  ```text
  struct FRobloxString {
      union { char inline_buf[0x10]; char* heap_ptr; }  // +0x00
      size_t length;                                     // +0x10
      size_t capacity;                                  // +0x18
  }
  ```
  - `capacity < 0x10` (and `length < 0x10`) → read inline buffer.
  - otherwise → follow `heap_ptr` (even when `length` later shrinks below
    `0x10`).
  - `length == 0 || length > 0x100` → treat as failed read (sentinel), never
    panic. Public API surfaces failure as `Err(StringReadError)`, not `"unknown"`
    (the sentinel is an internal detail).
- **Vector/array reading** with sanity bounds: element count above a configured
  max (default 0x1000) is treated as garbage, matching the reference SDK's
  guard against corrupted end-pointers.
- All reads go through a `MemReader` trait so unit tests can run against mock
  buffers without a live game.

### 3.3 `datamodel` (the Dex-equivalent)
- `Instance { addr: usize }` — a remote object reference, never dereferenced
  eagerly.
- Tree traversal (offsets from the `offsets` module, per client version;
  layout verified live 2026-12-28 against `version-52ce6b53b208434f`):
  - children: `[addr+children_container]` → container object holding
    `{ begin@+0x00, end@+0x08 }`; the array at `begin` is 16-byte
    `{ object, refcount }` slots. (`[addr+0x08]` is a self-pointer, not an
    end bound.)
  - name: `[[addr+name] + name_field]` → SSO string.
  - class name: `[[addr+class_descriptor] + class_name_field]` → pointer to
    an SSO string.
  - parent: single pointer field at `instance.parent`.
- **Cycle guard**: visited-set by address during full-tree walks.
- **Depth and count limits** with explicit truncation markers in output
  (`"truncated": true`) so agents can tell "no children" from "stopped at
  depth".
- **Property decoders** (v1 scope):
  | Class | Properties |
  |---|---|
  | `Instance` (base) | `Name`, `ClassName`, `Parent`, `Archivable`, `RobloxLocked` |
  | `BasePart` | `CFrame`, `Size`, `Color`, `Transparency`, `Anchored`, `CanCollide`, `Material`, `Position`, `Rotation`, `CollisionGroupId`, `CollisionGroup` |
  | `TriangleMeshPart` | `CollisionFidelity` (`MeshPart`, `UnionOperation`, `PartOperation`, …) |
  | `MeshPart` | `MeshId`, `TextureID`, `VertexCount`, `DoubleSided` |
  | `Team` | `TeamColor` (`BrickColor`) |
  | `BillboardGui` | `Size` (`UDim2`) |
  | `Humanoid` | `Health`, `MaxHealth`, `WalkSpeed`, `JumpPower`, `Team` |
  | `Player` | `Name`, `UserId`, `Character`, `Team`, `TeamColor`, `Neutral` |
  | `Camera` | `CFrame`, `FieldOfView`, `CameraType` |
  | `Workspace` | `CurrentCamera`, `FallenPartsDestroyHeight`, distributed-time helpers |
  | `Lighting` | `Ambient`, `Brightness`, `OutdoorAmbient`, `ClockTime`, `EnvironmentalThresholdIllumination` |
  | `Value*` | `.Value` for all `Value` subclasses |
  | `Model/Folder` | tree-only (children) |
  - Unsupported property types are reported as
    `{ "supported": false, "class": "...", "property": "..." }` — never
    guessed. New decoders are added per demand (see roadmap backlog).
- Decoder implementation notes (M1, `props.rs`):
  - Decoders are keyed by `(class, property)` → `ValueSpec` (type metadata —
    stable across client versions, lives in Rust). Offsets come from the
    loaded offsets file; a missing offset **or** a missing spec both yield
    the unsupported shape above.
  - `Via` offsets read through sub-objects: e.g. `BasePart.Position` is the
    `Primitive` pointer at `inst+0x178` → `prim+0xD4`, written in the file
    as `{"offset": "0xD4", "via": "Primitive"}`.
  - BasePart decoders apply unchanged to verified subclasses
    (`Part`, `MeshPart`, `WedgePart`, … — list in `props.rs`).
  - Enum tables (Material, CameraType) and bit patterns (e.g. the inverted
    Anchored bit at `prim+0x1B0` and CanCollide bit 1 `0x02` at `prim+0x1BE`)
    are type metadata, verified live.
  - Currently unsupported by design on this client (no offset or no spec):
    `Archivable`, `RobloxLocked`, `Humanoid.Team`,
    `Lighting.ClockTime`, `Lighting.EnvironmentalThresholdIllumination`,
    `Team.Score`, and `Team.ChildOrder`.
- **Output formats**: human table (default) and `--json` (machine). JSON tree
  schema is defined in §5.

### 3.4 `offsets`
- Offsets live in `offsets/<clientVersion>.json` files, committed to the repo.
  **No offsets are ever hardcoded in Rust code.**
- Schema (as committed; every offset is a hex string — `Direct` as a bare
  string, `Via` as an object carrying the decoder access pattern):
  ```json
  {
    "clientVersion": "version-52ce6b53b208434f",
    "clientDisplayVersion": "0.751.0.7511605",
    "platform": "windows-x64",
    "source": "https://www.rbxoffsets.com/api/v1/windows/offsets/…/verified/offsets.json",
    "retrievedAt": "2026-12-28",
    "verifiedLive": { "…": "provenance notes for live-verified entries" },
    "instance": {
      "children_container": "0x70", "name": "0x68", "name_field": "0x0",
      "class_descriptor": "0x18", "class_name_field": "0x8", "parent": "0x60"
    },
    "datamodel": {
      "fake_data_model_pointer": "0x940d350",
      "fake_data_model_to_datamodel": "0x1f8",
      "creator_id": "0x198", "game_id": "0x1a0", "place_id": "0x1a8",
      "place_version": "0x1c4"
    },
    "properties": {
      "Humanoid": { "Health": "0x184" },
      "BasePart": { "Position": { "offset": "0xD4", "via": "Primitive" } }
    },
    "checksum": "sha256:…"
  }
  ```
  `checksum` is reserved (not yet populated). Top-level keys the schema does
  not model (e.g. `verifiedLive`) are preserved verbatim across rewrites.
- Lookup: `attach` reads the client version → load matching offset file →
  error `OffsetsNotFound(version)` with instructions if missing. Search
  order: explicit `--offsets` dir → `$RBXKIT_OFFSETS_DIR` → `./offsets` →
  `<exe dir>/offsets` → `<exe dir>/../offsets`.
- `rbx offsets update [--version] [--pid] [--dry-run] [--offsets <dir>]`:
  fetch theo (`offsets.imtheo.lol/<version>/offsets.json`) first; on any
  failure fall back to the rbxoffsets verified tier (theo 404s for many
  recent clients). Both dumps share one shape
  (`Offsets: { class: { property: decimal } }` plus provenance headers);
  the structural `Instance`/`FakeDataModel`/`DataModel` classes map to the
  `instance`/`datamodel` sections, every other class feeds `properties`.
  Merge rules: existing `properties` entries are **never overwritten** —
  they may encode `Via` access patterns or live-verified values the dumps
  lack (the dumps have no `Humanoid.Health` or `Player.Character` at all);
  dump entries are added only where the file has none. Structural fields
  take the dump's value. Prints a summary (source used, N added / M kept,
  changed instance/datamodel fields) and refreshes `source`/`retrievedAt`.
  Write target: `--offsets` dir, else where the existing file was found,
  else `./offsets`.
- **Recovery path** (M3+): if published offsets lag a client update, a
  built-in pattern scanner (AOB signatures over the module's `.text`) can
  re-derive the critical offsets. Reference implementations exist in Rust
  (`LostZenom/Rust-Roblox-Pattern-Scanner`) and C++ (NOPDump, RbxDumperV2).

### 3.5 `watch`
- Polls a configured set of paths (or the whole tree at a low rate) on a
  background thread; diffs against the previous snapshot.
- Emits **NDJSON events** (schema in §5) to stdout or a file.
- Change detection:
  - property change → re-read the property at watched paths; compare decoded
    values (numeric epsilon for floats).
  - instance added/removed → children-set diff per parent.
  - player added/left → `Players` children diff (cheap, always-on candidate).
- Poll interval is configurable (`--hz`), default 4 Hz for path-watch, 0.5 Hz
  for whole-tree watch (tree walks are the expensive operation).
- Watch is stateless across runs (no persistence in v1).

### 3.6 `vision`
- **Capture**: DXGI Desktop Duplication (via the `windows` crate directly or
  `dxgi-capture-rs`), cropped to the Roblox window rect from `attach`.
  Fallback: `BitBlt` of the window DC (slower, works when duplication is
  unavailable).
- **Detection primitives** (v1, pure Rust `image` crate):
  - color thresholding (exact + tolerance) → bounding boxes of matching blobs
  - connected-component blob filtering (min/max pixel count)
  - template matching (normalized cross-correlation) with a similarity
    threshold
- **Optional feature `vision-opencv`**: full OpenCV bindings
  (`twistedfall/opencv-rust`) for advanced use ( contours, Hough, DNN/YOLO).
  Off by default because its build is heavy; the CLI works without it.
- `rbx shot` writes PNG; `rbx vision find` prints detections as JSON
  (box, score, centroid).

### 3.7 `project` (memory-driven perception — the killer feature)
- Read `Workspace.CurrentCamera.CFrame` + `FieldOfView` from memory.
- Read the target instance's pivot (`PrimaryCFrame`/`Position`).
- World → screen projection (standard perspective divide):
  ```text
  camSpace = camera.CFrame:PointToObjectSpace(target)
  if camSpace.Z >= nearClip → not visible
  ndc.x = (camSpace.X / -camSpace.Z) / (tan(fov/2) * aspect)
  ndc.y = (camSpace.Y / -camSpace.Z) / tan(fov/2)
  screen = window_origin + ((ndc.x + 1) / 2 * width,
                            (1 - ndc.y) / 2 * height)
  ```
- Output includes visibility, distance, and screen coords — this replaces CV
  for anything that exists in the DataModel, and it's exact.
- Caveat documented in AGENTS.md: only works for objects present in the
  client's DataModel at read time; effects/HUDs need `vision`.

### 3.8 `input`
- **Foreground mode (default)**: `SendInput` with **scancodes** (DirectInput
  style), not virtual-key codes — games frequently ignore VK-based injection.
  Primitives: `key_down/key_up/press(hold_ms)`, `mouse_down/mouse_up`,
  `move_to(x, y)` (absolute, with optional relative deltas for camera look),
  `click(button, x, y)`, `wheel(delta)`.
- **Background mode (`--bg`)**: `PostMessage`/`SendMessage` to the Roblox HWND.
  Documented limitations: keyboard events usually work; mouse movement for
  camera rotation is unreliable (Roblox consumes raw input for look). Use for
  "keep using my PC" scenarios only.
- Optional inter-input jitter (configurable via `--jitter` / `jitter_ms`) to avoid
  perfectly periodic input patterns.
- Focus handling: `rbx input` warns (and `--focus` forces) activating the
  Roblox window in foreground mode.

### 3.9 `gameapi`
- Thin HTTP client (reqwest) for Roblox public/Open-Cloud-adjacent endpoints:
  - place → universe mapping, place details (`games.roblox.com`,
    `apis.roblox.com` public endpoints)
  - server lists for a place (job IDs, player counts)
  - universe/place metadata for README-style reports
- Auth: none required in v1 (public endpoints). Open Cloud API-key support is
  backlog (needed for DataStores etc.).
- Purely auxiliary — the core observation/input path never depends on it.

### 3.10 `session` + Python SDK (`python/rbxkit.py`)
- Persistent stdio NDJSON bridge letting AI agents and humans write real Python
  with full control flow, sorting, and math while keeping Rust small and fast.
- `rbx session` keeps one `Attachment`, `Memory`, `Offsets`, `data_model`, and
  lazy DXGI `Capturer` alive across requests, reading NDJSON commands from
  stdin and flushing NDJSON responses to stdout.
- On recoverable errors when `is_alive()` is false (e.g. game rejoin
  mid-session), `serve_io` calls `reattach()` once and retries the command.
- `python/rbxkit.py` is a zero-dependency wrapper exposing `RbxClient`
  (`ping`, `reattach`, `tree`, `get`, `exists`, `project`, `workspace_parts`,
  `collision_groups`, `terrain_voxels`, `plan_path`, `shot`, `find_color`,
  `find_template`, `key`, `key_down`, `key_up`, `release_all_keys`,
  `mouse_down`, `mouse_up`, `release_all_mouse`, `click`,
  `click_target`, `move`, `wheel`, `wait`).

### 3.11 `world`, Rust planner (`nav.rs`) & steering template (`python/nav.py`)
- **`nav.rs`** (safe Rust, zero `unsafe`) is the canonical path planner,
  exposed via `rbx nav plan` (CLI) and the `plan_path` session command
  (`RbxClient.plan_path`):
  - Snapshots `workspace_parts`, `collision_groups`, and `terrain_voxels`
    directly inside Rust with zero JSON serialization of raw geometry.
  - Expands non-`Box` convex hulls (`Obb::from_part_hulls`), filters by
    `CollisionGroup` masks, rasterizes solid/water `Terrain` voxels, models
    `TrussPart` ladder climbing (`climb: true` edges), tracks part velocities
    via `MotionTracker` (works for both physics-driven and CFrame-tweened
    anchored parts), sweeps moving obstacles forward (`predict_horizon_s`),
    tags moving-platform waypoints (`platform`), and runs Tier 2
    `GridMap25D` (with `1.8×` swim cost, debug PNG via `image`) or Tier 3
    `SurfaceGraph3D`.
  - `Auto` mode selects `SurfaceGraph3D` when stacked walkable levels,
    `TrussPart` climb nodes, or moving-platform nodes exist near start/goal,
    else `GridMap25D`.
- **`world.rs`** (safe Rust, zero `unsafe`) exposes batch world geometry
  via `workspace_parts`, `collision_groups`, and `terrain_voxels` session
  commands:
  - Iterative DFS with cycle guard and subtree prefix pruning
    (`exclude` strips the local character rig and other unwanted subtrees).
  - Reads each `BasePart`'s `Primitive` pointer once and extracts `CFrame`
    (48 bytes: 9×f32 row-major rotation + 3×f32 position), `Size`,
    `Transparency`, `Anchored`, `CanCollide` (`prim+0x1BE` bit 1, `0x02`),
    and `CollisionGroupId` (`prim+0x1BD`) using loaded `Offsets` (nothing
    hardcoded).
  - `read_collision_groups` reads the 32×32 collision matrix from
    `Workspace.World.CollisionGroupTable`; `workspace_parts` resolves group
    names and filters non-colliding groups when `collider_group` is set.
  - For non-`Box` `TriangleMeshPart` instances (`MeshPart`, `UnionOperation`),
    `read_collision_hulls` extracts local convex hull AABBs **and** exact
    convex polyhedron half-space planes from `Primitive.Geometry` (decoding
    Havok SoA `FourVectors` vertex blocks via loaded `MeshGeometry` offsets,
    with per-snapshot caching by compound address and scale, falling back to
    AABB-only when vertex offsets are absent).
  - `collect_terrain_voxels` walks `Workspace.Terrain`'s `SmoothGrid` MIP-0
    chunk list and decodes solid occupancy, water occupancy, and material.
  - Radius filtering expands the sphere by each part's bounding-sphere radius
    (`0.5 * |size|`) so large floors like `Baseplate` remain included.
  - `only_collidable` drops parts with `CanCollide == Some(false)` early.
- **Non-blocking key holds**: `key_down` / `key_up` (foreground `SendInput`
  and background `PostMessageW`) let steering loops hold and diff WASD keys
  at ~35 Hz; `RbxClient` tracks `_held_keys` and calls `release_all_keys()` in
  `close()`.
- **`python/nav.py`** (stdlib only, zero external dependencies):
  - **`OBB` geometry**: oriented bounding box with `WedgePart` slope elevation
    (`top_y_at`), convex hull expansion (`from_part_hulls`), terrain voxel
    conversion (`terrain_voxels_to_obbs`), capsule clearance checks
    (`blocks_capsule`), and `is_solid()` (respecting `canCollide` and
    `CollisionGroup` masks).
  - **Tier 1 (`Steerer`)**: `compute_move_keys` projects the horizontal goal
    vector onto camera `CFrame` basis columns (`Forward = (-m13, -m33)`,
    `Right = (m11, m31)`); `walk_to_direct` diffs WASD holds, triggers jumps,
    recovers from stalls (jump + alternating strafe), and releases keys in
    `finally:`.
  - **Tier 2 (`GridMap25D`)**: 2.5D heightfield grid with 8-directional A*,
    diagonal corner-cutting guard, 2-cell jump-up edges across ledge buffer
    cells, swimmable water cell tagging (`1.8×` cost), LOS string-pulling that
    preserves `jump=True` waypoints, and a pure-stdlib debug PNG exporter.
  - **Tier 3 (`SurfaceGraph3D`)**: 3D multi-level walkable top-face sampling
    graph (clips large floors like 512×512 `Baseplate` to local `bounds_radius`
    before computing sample spacing) handling stacked floors, bridges over
    rooms, stairs, and horizontal jump gaps.
  - **`Navigator` facade**: auto-resolves the local player (with `Players`
    tree fallback when `Players.LocalPlayer` offset is absent), delegates
    planning to Rust `plan_path` by default (`use_rust_planner=True`,
    keeping the pure-Python planners available offline), refreshes routes
    every `replan_interval_s` (`0.6s`) against Rust's live `MotionTracker`,
    and waits for/tracks `platform`-tagged moving platforms in `Steerer`.
- **Known geometry limitations**:
  - **Exact convex polyhedron hulls:** `MeshPart` and `UnionOperation` hulls
    now decode exact half-space planes from Roblox's Havok `FourVectors`
    convex hull vertices (cached per asset+scale; capped at 512 vertices and
    48 non-AABB planes per child). Older offset files without the vertex
    offsets gracefully fall back to local AABBs.

---

## 4. Crate choices

| Concern | Crate | Notes |
|---|---|---|
| Win32 API | `windows` (windows-rs) | Official; `OpenProcess`, `ReadProcessMemory`, `SendInput`, `PostMessage`, DXGI, window enum |
| Screen capture | `windows` DXGI duplication (or `dxgi-capture-rs`) | High perf; `BitBlt` fallback |
| Images | `image` | v1 detection primitives; PNG output |
| OpenCV (optional) | `opencv` (twistedfall) | Behind `vision-opencv` feature; heavy build |
| CLI | `clap` (derive) | Subcommands mirror the surface in README |
| Serialization | `serde`, `serde_json` | Tree dumps, events, offsets, session NDJSON |
| HTTP | `ureq` (native-tls) | `offsets update` |
| Errors | `thiserror` | Core `Error` enum with exit-code mapping shared with CLI |

**No async runtime in v1.** The watch loop and session bridge are plain
threads + channels; the workload is one process, one window, low rates.
Re-evaluate only if multiple clients or high-rate event streams are needed.

---

## 5. Data formats

### 5.1 Tree dump (`rbx tree --json`)
```json
{
  "clientVersion": "version-4ea8e85481e34f46",
  "capturedAt": "2026-12-28T12:00:00Z",
  "durationMs": 412,
  "truncated": false,
  "root": {
    "name": "DataModel",
    "class": "DataModel",
    "path": "",
    "children": [
      {
        "name": "Workspace",
        "class": "Workspace",
        "path": "Workspace",
        "children": [
          { "name": "SpawnLocation", "class": "SpawnLocation",
            "path": "Workspace.SpawnLocation", "children": [] }
        ]
      }
    ]
  }
}
```
Properties are fetched lazily per-node only when requested (`--props` or via
`get`), so tree dumps stay fast on huge worlds.

### 5.2 Property read (`rbx get --json`)
```json
{
  "path": "Workspace.SpawnLocation",
  "property": "CFrame",
  "supported": true,
  "type": "CFrame",
  "value": { "position": { "x": 0, "y": 3, "z": 0 },
             "rotation": { "m11": 1, "m22": 1, "m33": 1 } }
}
```
Unsupported: `{ "supported": false, "class": "Humanoid", "property": "SomeNewProp" }`.

### 5.3 Watch events (NDJSON, one object per line)
```json
{"ts":"...","event":"property_changed","path":"Workspace.Mob.Humanoid.Health","old":100.0,"new":75.5}
{"ts":"...","event":"instance_added","path":"Workspace.Mob","class":"Model"}
{"ts":"...","event":"instance_removed","path":"Workspace.Mob","class":"Model"}
{"ts":"...","event":"player_joined","name":"Player1","userId":123}
{"ts":"...","event":"player_left","name":"Player2","userId":456}
```

### 5.4 Session protocol (`rbx session`, NDJSON)
Request (one JSON object per line on stdin):
```json
{"id":1,"cmd":"ping"}
{"id":2,"cmd":"get","path":"Workspace.DistributedGameTime"}
{"id":3,"cmd":"project","path":"Players.Me.PlayerGui.HUD.GameHUD.LeftControls.IndexBTN"}
{"id":4,"cmd":"click","project":"Players.Me.PlayerGui.HUD.GameHUD.LeftControls.IndexBTN","jitter_ms":20}
{"id":5,"cmd":"vision_find","color":"#14c8ff","tolerance":35,"min_px":500}
{"id":6,"cmd":"workspace_parts","center":[0,3,0],"radius":160,"exclude":["Workspace.Me"],"only_collidable":true,"collider_group":0,"include_hulls":true}
{"id":7,"cmd":"collision_groups"}
{"id":8,"cmd":"terrain_voxels","center":[-50,8,-50],"radius":60,"min_occupancy":0.05,"max_voxels":20000}
{"id":9,"cmd":"plan_path","target":"Workspace.Fixtures.WedgePartFixture","mode":"auto"}
{"id":10,"cmd":"key_down","key":"W","bg":false}
{"id":11,"cmd":"key_up","key":"W","bg":false}
{"id":12,"cmd":"quit"}
```
Response (one JSON object per line on stdout):
```json
{"ok":true,"id":2,"data":{"path":"Workspace","property":"DistributedGameTime","supported":true,"type":"number","value":123.4}}
{"ok":false,"id":9,"error":"...","code":4}
```

---

## 6. Detection & risk analysis (Hyperion/Byfron posture)

What Hyperion/Byfron looks for (per public research): injected code/modules,
hooked function pointers, modified memory pages, executors writing memory.

rbxkit's posture:
- **No allocation, no threads, no writes in the target.** The client sees only
  a process handle opened with `PROCESS_VM_READ`.
- **Targeted reads along known pointer chains** — no bulk `.text`/heap scans
  in hot paths (the optional M3 pattern scanner does scan `.text`, but only
  on demand during offset recovery, not during normal inspection).
- **Input footprint**: `SendInput` events carry the `LLMHF_INJECTED` flag —
  detectable by low-level hooks, though Roblox's anti-cheat has historically
  focused on memory/injection integrity rather than acting on that flag alone.
  Timing jitter on input actions can vary periodicity.
- **Known residual risks** (documented, accepted):
  - Reading memory is **not invisible**: `OpenProcess(PROCESS_VM_READ)` leaves
    an observable kernel handle and `rbx` runs as an external user-mode process.
  - Server-side anti-cheat can still infer non-human or scripted input from
    behavior.
  - Roblox ToS technically disallows third-party memory inspection and synthetic
    input; accounts can be restricted, so use a dedicated test/alt account.
  - A future client update could actively flag `PROCESS_VM_READ` handles or
    add kernel-level checks; keeping the handle minimal (`VM_READ` only) does
    not prevent handle enumeration.

---

## 7. Failure semantics

- Every remote read is fallible: `Result<T, MemError>`; short reads and
  invalid addresses are errors, never panics.
- Garbage guards (end ≤ start, count > max, string length > 0x100) produce
  `Err(GarbageRead)` so callers can distinguish "empty" from "corrupted
  offsets" — this distinction drives the troubleshooting table in AGENTS.md.
- The CLI maps errors to exit codes: `0` ok, `1` runtime error, `2` attach
  failure, `3` offsets missing/stale, `4` bad arguments. Agents branch on
  these.
- No partial-JSON surprises: `--json` output is always one complete document
  (or NDJSON line) even on mid-walk failure; failures are reported in-band
  (`"error": ...`) rather than by breaking the stream.

---

## 8. References (research basis)

- `FedoraV3/roblox-external-sdk` (C++23) — SSO string layout, instance field
  chains, sanity guards. Ported concepts, not code.
- `lolct/RobloxMemoryAPI` (Python, MIT) — DataModel API shape
  (`client.DataModel.Players.LocalPlayer...`), external-mode design from the
  Dig Macro project.
- `offsets.imtheo.lol` and `rbxoffsets.com` — published per-client offsets.
- `LostZenom/Rust-Roblox-Pattern-Scanner`, NOPDump, RbxDumperV2 — offset
  re-derivation references.
- `SonicKinder/tsb-auto-fisher` — no-injection CV input/capture reference: dual input
  backends (SendInput / PostMessage), detection robustness patterns, retry
  logic.
- `twistedfall/opencv-rust`, `dxgi-capture-rs`, `windows` crate — Rust
  ecosystem verification (Dec 2026).
- Hyperion/Byfron public analyses (kytech.cloud, unknowncheats threads) —
  external-read detection posture.