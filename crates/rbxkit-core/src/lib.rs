//! rbxkit-core — external (no-injection) Roblox observation primitives.
//!
//! Module map (docs/ARCHITECTURE.md §3):
//! - [`attach`]: process discovery + read-only handle + client version
//! - [`memory`]: the only `unsafe` module; `MemReader` (no write path)
//! - [`offsets`]: offset-file loading (`offsets/<clientVersion>.json`)
//! - [`datamodel`]: DataModel resolution + tree walk
//! - [`props`]: M1 property decoders (docs/ARCHITECTURE.md §3.3)
//! - [`watch`]: snapshot-diff event engine (docs/ARCHITECTURE.md §3.5)
//! - [`time`]: timing helpers
//!
//! M2+ will add `vision`, `input`, `gameapi`, `recipes`.

pub mod attach;
pub mod datamodel;
pub mod error;
pub mod memory;
pub mod offsets;
pub mod props;
pub mod time;
pub mod watch;
