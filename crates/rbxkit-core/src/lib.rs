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
//! - [`session`]: persistent NDJSON bridge for Python/external scripts
//! - [`world`]: batch `BasePart`, `CollisionGroupTable`, and `Terrain` snapshots
//! - [`nav`]: safe-Rust 3-tier path planner (`GridMap25D`, `SurfaceGraph3D`, `VoxelNavMesh3D`)
//! - [`navmesh3d`]: multi-layer 3D voxel NavMesh with fence anti-leak & 3D LOS smoothing
//! - [`physics`]: real-time swept-capsule kinematic physics & MPC rollout predictor
//! - [`time`]: timing helpers
//!
//! Win32 FFI `unsafe` is confined to `attach`, `memory`, `vision::capture`,
//! and `input`.

pub mod attach;
pub mod datamodel;
pub mod error;
pub mod input;
pub mod memory;
pub mod nav;
pub mod navmesh3d;
pub mod offsets;
pub mod physics;
pub mod project;
pub mod props;
pub mod session;
pub mod time;
pub mod vision;
pub mod watch;
pub mod world;
