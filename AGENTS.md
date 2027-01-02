# AGENTS.md — how AI agents use rbxkit

This file is the contract between AI agents and the `rbx` CLI. Read this first,
then follow the workflows below. The full design rationale lives in
[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).

## What rbxkit can and cannot do

**Can:**
- Attach to the running Roblox client and read its DataModel (read-only)
- Dump the instance tree (Dex-style) and query single properties
- Watch live state changes and emit events
- Capture the screen, detect colors/templates/blobs
- Project world coordinates to screen coordinates (via the game's camera)
- Send OS-level keyboard/mouse input (foreground and background modes)
- Script anything via `rbx session` (persistent NDJSON bridge) + `python/rbxkit.py`

**Cannot (by design):**
- Write to game memory (no setters — this is a guarantee, not a gap)
- Execute Lua inside the game (no executor/injection)
- Read properties that the memory layer doesn't decode yet (check
  `rbx get --json` output; unsupported types are reported as
  `{"supported": false, ...}`, not guessed)

## Standard workflow

1. **Attach and verify:**
   ```
   rbx attach
   ```
   Confirms the Roblox process, PID, window, and client version. If it fails,
   see *Troubleshooting* below before doing anything else.

2. **Explore the game:**
   ```
   rbx tree --depth 2              # top-level overview
   rbx tree --path Workspace       # drill into a branch
   rbx get Workspace.Something.Name
   ```
   Use `--json` (redirected, e.g. `> tree.json`) when you need to analyze
   large trees offline.

3. **Watch for triggers** (when polling manually is too slow):
   ```
   rbx watch --paths Workspace.Mob.Humanoid.Health --ndjson
   ```

4. **Locate things on screen:**
   - If you know the DataModel path (3D `BasePart`/`Model` **or** 2D
     `PlayerGui` `GuiBase2D` button): `rbx project <path>` → screen coords
     (exact, no CV needed — preferred).
   - Otherwise: `rbx vision find --color <hex>` or `--template <png>`.

5. **Act:**
   ```
   rbx input click <x> <y> --focus
   rbx input key W --hold 250 --focus
   ```
   Foreground mode requires the Roblox window focused (pass `--focus` to
   activate it). Negative multi-monitor coordinates work directly. Background
   mode (`--bg`) is best-effort: keyboard usually works, mouse-look does not.

6. **For repeatable behavior, write a Python script** in `scripts/` using
   `python/rbxkit.py` (which keeps a single `rbx session` process open for
   sub-millisecond reads, cached DXGI capture, and automatic re-attach):
   ```python
   from rbxkit import RbxClient

   with RbxClient(focus=True) as rbx:
       hit = rbx.project("Players.<me>.PlayerGui.HUD.GameHUD.LeftControls.IndexBTN")
       if hit["visible"]:
           rbx.click(hit["screen"]["x"], hit["screen"]["y"], jitter_ms=25)
   ```
   Run it with `python scripts/my_script.py`.

## Rules for agents

- **Never assume writes are possible.** If a script or test needs a value change, it must
  go through input (clicking the game's own UI) or the game's own logic — the
  memory layer only reads.
- **Prefer `rbx project` over vision** when the target exists in the DataModel.
  It is exact and cheap. Fall back to vision only for things memory can't see
  (other players' HUDs, effects, UI rendered outside the DataModel).
- **Re-check `rbx attach` after any Roblox client update.** If `rbx tree`
  returns empty children or `unknown` names, offsets are stale → run
  `rbx offsets update` (see troubleshooting).
- **Respect elevation:** if `rbx attach` reports the handle as inaccessible,
  the Roblox client is elevated; re-run the agent's shell elevated.
- **Long-running watches:** use `rbx watch --ndjson` and stream-parse; don't
  block on `rbx tree` over huge worlds without `--depth` or `--path`.

## Troubleshooting quick reference

| Symptom | Likely cause | Fix |
|---|---|---|
| `attach: process not found` | No game running / wrong process name | Launch Roblox; check `rbx attach --all` |
| `attach: handle denied` | Roblox is elevated, rbx is not | Run elevated |
| All names/classes are `unknown` | Stale offsets after client update | `rbx offsets update`, retry |
| Tree dumps but every instance has 0 children | Children offset moved | `rbx offsets update`; if that fails, pattern scanner (backlog) |
| `get` fails on a property | Type not decoded yet | Report as a gap; use vision as workaround |
| Input does nothing in-game | Window not focused / wrong input mode | Focus Roblox; drop `--bg`; use scancode mode |
| Camera doesn't move with `--bg` input | PostMessage limitation | Use foreground `SendInput` mode |

## Script authoring checklist

- [ ] Guard conditions and handle `None` / `visible == False` cleanly (games change)
- [ ] Add small randomized delays (`jitter_ms`) on input actions
- [ ] Make loops idempotent: re-running after a crash shouldn't double-act
- [ ] Log meaningful state on each loop iteration for debugging