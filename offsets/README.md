# offsets/

Per-client-version offset files. One JSON file per Roblox client version,
named `<clientVersion>.json` (e.g. `version-4ea8e85481e34f46.json`).

- Schema and workflow: see [docs/ARCHITECTURE.md §3.4](../docs/ARCHITECTURE.md)
  and [docs/DEVELOPMENT.md §5](../docs/DEVELOPMENT.md).
- Updated via `rbx offsets update` (M1) or by hand during M0.
- **No offsets are hardcoded in Rust code** — everything loads from here.