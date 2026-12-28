//! Screen capture and computer-vision primitives (docs/ARCHITECTURE.md §3.6).
//!
//! - [`capture`]: DXGI Desktop Duplication with seamless `BitBlt` fallback
//!   (Win32 FFI `unsafe` boundary).
//! - [`detect`]: pure-Rust hex color blob detection and NCC template matching.

pub mod capture;
pub mod detect;

pub use capture::{capture_rect, CaptureBackend, CaptureFrame, CaptureRect, Capturer};
pub use detect::{find_color, find_template, parse_hex_color, Detection};

use std::path::Path;

use crate::error::{Error, Result};

/// Load a PNG image as RGBA8 (for `--image` and `--template` inputs).
pub fn load_png(path: &Path) -> Result<image::RgbaImage> {
    Ok(image::open(path)
        .map_err(|e| Error::Other(format!("failed to open '{}': {e}", path.display())))?
        .to_rgba8())
}
