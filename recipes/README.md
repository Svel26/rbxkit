# recipes/

Automation recipes (JSON). Agents author these; `rbx run <file>` executes them.

- Schema: [docs/ARCHITECTURE.md §5.4](../docs/ARCHITECTURE.md).
- Authoring checklist: [AGENTS.md](../AGENTS.md#recipe-authoring-checklist).

## Usage

```powershell
rbx run recipes/auto-clicker.json --focus
rbx run recipes/ui-watcher.json --focus --dry-run --ndjson
rbx run recipes/grind-loop.json --max-iterations 5 --focus
```

Common flags: `--dry-run`, `--max-iterations <N>`, `--focus`, `--bg`, `--ndjson`, `--pid <N>`, `--offsets <dir>`.

## Examples

- `auto-clicker.json` — clicks a projected DataModel target when its `Health < 100`.
- `ui-watcher.json` — detects a color-matched HUD element via `vision` and clicks its centroid.
- `grind-loop.json` — periodic `time.elapsed_ms` walk (`W`) + wait + interact (`E`) loop.
