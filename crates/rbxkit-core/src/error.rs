//! Core error types.
//!
//! Exit-code mapping (docs/DEVELOPMENT.md): `0` ok, `1` runtime, `2` attach,
//! `3` offsets, `4` bad arguments (clap usage errors and
//! [`Error::BadArguments`]).

use std::path::PathBuf;
use thiserror::Error;

#[derive(Debug, Error)]
pub enum Error {
    // ---- attach (exit 2) ----
    #[error("no RobloxPlayerBeta.exe process found — launch a Roblox game first")]
    NoProcess,

    #[error("multiple Roblox processes found (pids: {}); pass --pid <N> to pick one", pids.iter().map(u32::to_string).collect::<Vec<_>>().join(", "))]
    MultipleProcesses { pids: Vec<u32> },

    #[error(
        "open process {pid} failed: {message}\nhint: if Roblox runs elevated, rbx must run elevated too"
    )]
    HandleDenied { pid: u32, message: String },

    #[error("cannot determine client version from {path}\nexpected a path like ...\\Versions\\version-<hash>\\RobloxPlayerBeta.exe")]
    ClientVersion { path: PathBuf },

    #[error("main module {module} not found in process {pid}")]
    NoModule { pid: u32, module: String },

    #[error("no visible main window found for process {pid}")]
    NoMainWindow { pid: u32 },

    // ---- offsets (exit 3) ----
    #[error("no offset file for client version {version}\nsearched:{searched}\nsee offsets/README.md for how to add one")]
    OffsetsNotFound { version: String, searched: String },

    #[error("offset file {path} is malformed: {message}")]
    OffsetsMalformed { path: PathBuf, message: String },

    #[error("offset file {path} targets {found} but the running client is {running}")]
    OffsetsMismatch {
        path: PathBuf,
        found: String,
        running: String,
    },

    // ---- bad arguments (exit 4) ----
    #[error("{message}")]
    BadArguments { message: String },

    // ---- runtime (exit 1) ----
    #[error("read failed at 0x{addr:x}")]
    ReadFailed { addr: u64 },

    #[error("DataModel not found — is a game fully loaded? (fakeDataModel=0x{fake:x}, dataModel=0x{real:x})")]
    DataModelNotFound { fake: u64, real: u64 },

    #[error("path segment '{segment}' not found under {parent}")]
    PathNotFound { parent: String, segment: String },

    #[error("win32: {message}")]
    Win32 { message: String },

    #[error("{0}")]
    Other(String),
}

impl Error {
    /// Process exit code for this error (docs/DEVELOPMENT.md).
    pub fn exit_code(&self) -> i32 {
        match self {
            Error::NoProcess
            | Error::MultipleProcesses { .. }
            | Error::HandleDenied { .. }
            | Error::ClientVersion { .. }
            | Error::NoModule { .. }
            | Error::NoMainWindow { .. } => 2,
            Error::OffsetsNotFound { .. }
            | Error::OffsetsMalformed { .. }
            | Error::OffsetsMismatch { .. } => 3,
            Error::BadArguments { .. } => 4,
            _ => 1,
        }
    }
}

pub type Result<T> = std::result::Result<T, Error>;
