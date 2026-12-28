# scripts/

Python automation scripts built on top of [`python/rbxkit.py`](../python/rbxkit.py)
and the persistent `rbx session` NDJSON bridge (zero external Python dependencies).

## Running

```powershell
python scripts/toggle_ui.py
python scripts/ui_watcher.py
python scripts/grind_loop.py
```

By default `RbxClient` looks for `target/release/rbx.exe`, then `target/debug/rbx.exe`,
then `rbx` on `PATH` (override with `RBX_BIN`).

## Examples

- `toggle_ui.py` — opens and closes a `PlayerGui` menu using pure memory projection (`click_target`).
- `ui_watcher.py` — watches for a color-matched HUD element via DXGI vision and clicks its centroid.
- `grind_loop.py` — periodic walk (`W`) + wait + interact (`E`) loop with randomized jitter.
- `nav_demo.py` — navigates the local player to a DataModel path or `(x, y, z)` coordinate using `python/nav.py` (`auto`/`direct`/`grid25d`/`surface3d`).
