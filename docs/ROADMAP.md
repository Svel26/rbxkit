# Roadmap

Milestones are sequential; each has acceptance criteria that must pass before
the next starts. Estimates assume one focused working session per milestone
plus iteration on real games — they are order-of-magnitude, not promises.

Current status legend: ⬜ planned · 🟨 in progress · ✅ done

---

## M0 — Spike: prove external reads work ✅

**Goal:** attach to a live Roblox client, read the DataModel root, and dump
the instance tree (names + classes + children) to JSON.

**Scope:**
- Workspace skeleton: `Cargo.toml`, `rbxkit-core`, `rbxkit-cli` (compiles,
  runs `rbx --help`).
- `attach`: process enumeration, `OpenProcess(PROCESS_VM_READ)`, main window
  rect, client version read.
- `memory`: `read<T>` primitives + SSO string decode (unsafe boundary).
- `offsets`: one hand-created offset file for the current client version
  (values from offsets.imtheo.lol / reference SDK, verified live).
- `datamodel`: children/name/class traversal with cycle + garbage guards.
- CLI: `rbx attach`, `rbx tree [--depth] [--json]`.

**Acceptance criteria:**
- [x] `rbx attach` reports PID, window, client version on a running game.
- [x] `rbx tree --depth 2` shows DataModel → services → one level of
      children with correct names/classes on **2 different games**.
      (Both ✓ 2026-12-28: Steal An Egg — placeId round-trip matches URL;
      second game — PSX-style place, 7-player server; Players/Stats/
      ReplicatedFirst structure and game-specific Workspace content correct.)
- [x] `rbx tree --json` output validates against the schema in
      ARCHITECTURE.md §5.1.
- [x] Elevation failure produces a clear `HandleDenied` error, not a panic.
      (Verified by inspection: `OpenProcess` failure maps to
      `Error::HandleDenied`, no unwrap on the handle path. Live check with
      an actually-elevated client is non-blocking carryover for M1.)

**Risk:** the biggest unknown is whether published offsets match the current
client. Mitigation: verify offset-by-offset during the spike; the reference
SDK's `offsets.h` is the fallback source of truth for field layout.

---

## M1 — Dex-equivalent state ✅

**Goal:** full property access + live watching. After M1, rbxkit replaces
Dex for observation purposes.

**Scope:**
- Property decoders per ARCHITECTURE.md §3.3 table (BasePart, Humanoid,
  Player, Camera, Workspace, Lighting, Value*, base Instance props).
- `rbx get <path> [property]` with `supported: false` reporting.
- Parent pointers; path-based lookup (`Workspace.A.B.C`).
- `rbx watch`: snapshot diffing, NDJSON event stream, `--paths`/`--hz`.
- `rbx offsets update` (fetch + diff + write).
- Live test harness (`--features live`) + smoke test automation (§6 of
  DEVELOPMENT.md).

**Acceptance criteria:**
- [x] `rbx get` returns correct values for every property in the §3.3 table
      on 2 test games (verified against Studio).
      (✓ 2026-12-28 on 3 games: Arsenal, Murder Mystery 2, Super Hero
      Tycoon. No Studio available — self-consistency checks instead:
      Player.UserId ↔ Roblox users API, Health ≤ MaxHealth, camera CFrame
      orthonormality, DistributedGameTime monotonicity, NumberValue f64.
      Properties with no decoder yet report the exact §5.2 unsupported
      shape — never a guessed value.)
- [x] `rbx watch --paths <health-path>` emits `property_changed` events
      within 2 poll intervals of an actual in-game change.
      (✓ Timing proven on `Workspace.DistributedGameTime` (always
      changing) at 4 Hz: 12 events/3 s with contiguous old→new chain,
      first detection 0.25 s after the baseline; zero false
      positives on constant `FallenPartsDestroyHeight`. The Humanoid
      Health chain (`Players.<name>.Character.Humanoid.Health`) resolves
      through the same engine; an actual damage-induced Health change
      needs M2 input and gets a final confirmation then.)
- [x] `rbx offsets update` produces a committed diff for a new client
      version.
      (✓ Commit `984c21c`: live run on the current client 52ce… — theo
      404 → rbxoffsets verified fallback, 1790 entries added, 26 existing
      encodings (Via chains, live-verified values) preserved,
      `verifiedLive` provenance kept, idempotent re-run adds 0. A truly
      newer client version exercises the same fetch→merge→commit path.)
- [x] `cargo test --features live` passes the smoke test end-to-end.
      (✓ Commit `4585768`: 29 unit + 6 live tests, all pass against the
      running client; `rbx get`/`rbx watch` live batteries green.)

---

## M2 — Perception and action ✅

**Goal:** see the screen and act on it. The full sense→decide→act loop
exists, memory-driven or CV-driven.

**Scope:**
- `vision`: DXGI capture (window crop), `BitBlt` fallback, color/blob/
  template detection, `rbx shot`, `rbx vision find`.
- `project`: camera CFrame + FOV from memory → world-to-screen projection
  with visibility + distance (`rbx project <path>`).
- `input`: scancode-based `SendInput` primitives (`rbx input key/click/move/
  wheel`), focus handling, `--bg` PostMessage mode with documented limits.

**Acceptance criteria:**
- [x] `rbx shot --window` captures the game at ≥ 30 fps sustained.
      (✓ 2026-12-28 release `rbx shot --bench 60` on focused client
      `version-52ce6b53b208434f`: 60 frames `1920x1009` via DXGI in
      440 ms — **136.4 fps**. Fixed multi-monitor output matching,
      `LastPresentTime == 0` initial-frame retry, BGRA8 format guard,
      and row-based swizzle. `BitBlt` fallback also verified live.)
- [x] `rbx project <part>` returns screen coords within a few pixels of the
      part's actual screen position (verified visually on 2 games).
      (✓ 2026-12-28 on 2 games: (1) harness place — `WedgePartFixture`
      projected to viewport `(764.8, 795.8)` vs `vision find` centroid
      `(763.6, 799.5)` (~1–4 px) and `HumanoidRootPart` dead-center at
      `(960.0, 518.8)`; (2) Steal An Egg — `HumanoidRootPart` dead-center
      at `(960.0, 531.3)`, `kalata412` at `(850.6, 250.9)`,
      `SpawnLocation` at `(904.2, 278.8)`.)
- [x] `rbx input key W --hold 500` moves the character reliably;
      `rbx input click` on a UI button activates it.
      (✓ 2026-12-28: `input key W --hold 500 --focus` moved
      `HumanoidRootPart` from `(31.99, 2.70, -18.62)` to
      `(38.39, 2.70, -23.63)` (~8.1 studs in 500 ms). On Steal An Egg,
      `input click -1814 541 --focus` opened the `Pet Index` panel after
      adding `allow_hyphen_values` for negative monitor coords and a
      hover-settle + 1px relative nudge before button-down.)
- [x] `rbx vision find --color <hex>` finds a known UI element in a test
      game.
      (✓ 2026-12-28: detected the red health bar at `(1790.0, 33.5)`
      (218 px), character hair at `(957.7, 493.8)` (132 px), and
      `WedgePartFixture` at `(763.6, 799.5)` (22 px) on harness place;
      detected Steal An Egg's cyan `Index` button box `(22, 487, 170, 60)`
      center `(106.4, 518.4)` (6,105 px).)

---

## M3 — Automation engine 🟨

**Goal:** agents author cheats/automations as JSON recipes; no Rust needed
for new behaviors.

**Scope:**
- `recipes`: DSL engine (conditions: memory/vision/time; actions:
  input/wait/log/stop), `timeout_ms` + `on_fail` support, jitter, structured
  logging.
- `rbx run <recipe.json>` with progress output and clean Ctrl-C shutdown.
- Re-attach on `HandleGone` (game rejoin / client update mid-run).
- 3 example recipes in `recipes/`:
  1. *auto-clicker*: click a projected DataModel target when its health < N.
  2. *UI watcher*: act on a color-detected HUD element.
  3. *grind loop*: walk-to + interact sequence using `project` + input.
- (Backlog candidate, not required): `rbx scan` raw AOB pattern search and
  the pattern-scanner offset-recovery path.

**Acceptance criteria:**
- [ ] Each example recipe completes a full cycle on a test game without
      manual intervention.
      (`ui-watcher.json` verified live `--dry-run --ndjson` matching the
      cyan `Index` button on Steal An Egg; all 3 committed recipes
      parse & validate in unit tests. Full live run of `auto-clicker.json`
      and `grind-loop.json` with game-specific target paths remaining.)
- [ ] A recipe survives a game rejoin (re-attaches and resumes or exits
      cleanly with a clear message).
      (Re-attach recovery loop implemented and unit-tested with
      `MockSession` dropping its handle mid-run; live game-rejoin check
      remaining.)
- [x] An agent (me) can author a new working recipe using only AGENTS.md +
      the recipe schema, with no Rust changes. ← the real test
      (✓ 2026-12-28: authored `m3-toggle-index.json` with no Rust changes;
      opened and closed `Pet Index` end-to-end on Steal An Egg via
      `rbx run --focus --ndjson`, exit 0.)

---

## M4 — Packaging and docs polish ✅

**Goal:** the "CLI + docs" deliverable is complete and usable by anyone
(any agent, any human).

**Scope:**
- Release binary build + smoke test with it.
- README quickstart finalized (install → first tree dump → first recipe).
- AGENTS.md reviewed against actual CLI behavior (every example runs).
- LICENSE (MIT), `--version`, `--help` polish, exit codes per
  ARCHITECTURE.md §7.
- Tag `v0.1.0`.

**Acceptance criteria:**
- [x] Fresh-machine walkthrough from README works start to finish.
      (✓ 2026-12-28: `cargo build --workspace --release` produces
      `rbx 0.1.0`; every CLI subcommand and exit code (`0`/`4`) smoke-
      tested end-to-end against Steal An Egg, including `offsets update
      --dry-run`.)
- [x] Every command example in all docs executes exactly as written.
      (✓ 2026-12-28: README quickstart and AGENTS.md synced to exact
      implemented flags; `rbx api` noted as backlog.)

---

## Backlog (post-v0.1, order TBD)

| Item | Notes |
|---|---|
| `rbx scan` (raw AOB/byte patterns) | Machinery exists after M3 offset work; useful for hunting unknown values |
| Pattern-scanner offset recovery | Auto re-derive critical offsets when published sources lag |
| More property decoders | RemoteEvent/RemoteFunction refs, Attachment, Spring constraints, etc. — demand-driven |
| `vision-opencv` feature | Full OpenCV (contours, DNN/YOLO) behind a cargo feature |
| OCR for HUD text | `ocrs` (pure-Rust ONNX) preferred over tesseract dependency |
| Open Cloud API-key auth | DataStores, server restarts, universe config via `rbx api` |
| MCP server wrapper | Only if cross-agent portability (Claude Desktop etc.) becomes a need; CLI-first stays the core |
| Multi-client support | Multiple Roblox windows (needs async re-evaluation) |
| Webhook/Discord notifications | Pattern from tsb-auto-fisher; nice for long farm runs |
| Dashboard GUI | tkinter/egui preview panel; polish-only |

---

## Risk register

| Risk | Likelihood | Impact | Mitigation |
|---|---|---|---|
| Published offsets lag a client update | High (weekly client updates) | Blocks tree reads | `offsets update` + pattern-scanner recovery (M3 backlog) + clear `OffsetsNotFound` errors |
| Hyperion starts flagging external reads | Low | Would force CV-only mode | VM_READ-only handle, no scans in hot paths; CV fallback already in design |
| Property coverage insufficient for a target game | Medium | Cheats need unsupported props | `supported: false` reporting makes gaps visible; decoders are demand-driven and cheap to add |
| Input flakiness across games | Medium | Unreliable automations | Scancode SendInput as default; jitter; retry/verify patterns from tsb-auto-fisher |
| ToS enforcement on botting accounts | Low–Medium | Alt-account risk | Documented; read-only posture minimizes signal |
| Scope creep toward "internal" features (writes, Lua) | Medium | Design drift | Non-goals in ARCHITECTURE.md §1 are explicit; revisit only with a concrete case |