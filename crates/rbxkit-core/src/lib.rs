//! rbxkit-core — external (no-injection) Roblox observation primitives.
//!
//! Module map (docs/ARCHITECTURE.md §3):
//! - [`attach`]: process discovery + RAII read-only handle + client version
//! - [`memory`]: `MemReader` + `ReadProcessMemory` (no write path)
//! - [`offsets`]: offset-file loading (`offsets/<clientVersion>.json`)
//! - [`datamodel`]: DataModel resolution + tree walk
//! - [`props`]: M1 property decoders (docs/ARCHITECTURE.md §3.3)
//! - [`watch`]: snapshot-diff event engine (docs/ARCHITECTURE.md §3.5)
//! - [`project`]: camera CFrame + FOV / 2D GuiBase2D projection (§3.7)
//! - [`vision`]: DXGI/BitBlt screen capture + color/template detection (§3.6)
//! - [`input`]: scancode `SendInput` / `--bg` `PostMessage` primitives (§3.8)
//! - [`recipes`]: declarative JSON automation DSL engine (§3.10, §5.4)
//! - [`time`]: timing helpers
//!
//! Win32 FFI `unsafe` is confined to `attach`, `memory`, `vision::capture`,
//! and `input`. M4 will focus on packaging and docs polish.

pub mod attach;
pub mod datamodel;
pub mod error;
pub mod input;
pub mod memory;
pub mod offsets;
pub mod project;
pub mod props;
pub mod recipes;
pub mod time;
pub mod vision;
pub mod watch;
