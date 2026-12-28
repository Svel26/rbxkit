//! Read-only access to the Roblox client's virtual memory.
//!
//! **This is the only module that contains `unsafe`** (docs/DEVELOPMENT.md
//! §4). The process handle is opened with `PROCESS_VM_READ` only (see
//! [`crate::attach`]), so the OS itself enforces the read-only guarantee:
//! no code path in this crate can write to the target.
//!
//! String layout (SSO, from the FedoraV3/roblox-external-sdk reference):
//! Roblox `FString` is a small-string-optimized UTF-8 string:
//!
//! ```text
//! +0x00  union { char inline_buf[0x10]; char* heap_ptr; }
//! +0x10  size_t length
//! +0x18  size_t capacity
//! ```
//!
//! If `length < 0x10` the characters live inline at `+0x00`; otherwise
//! `+0x00` is a pointer to heap-allocated characters. A `length` above
//! [`SSO_MAX_LEN`] means we read a garbage pointer (sentinel), not a real
//! string.

use windows::Win32::Foundation::HANDLE;
use windows::Win32::System::Diagnostics::Debug::ReadProcessMemory;

use crate::error::{Error, Result};

/// Inline-buffer capacity of an SSO string (bytes).
const SSO_INLINE_CAP: u64 = 0x10;
/// Lengths above this are treated as garbage (failed read sentinel).
const SSO_MAX_LEN: u64 = 0x100;
/// Pointers below this are considered null-ish.
const MIN_VALID_PTR: u64 = 0x1000;

/// Read-only view of another process's memory.
///
/// The trait deliberately has **no write method** — read-only is a design
/// guarantee, not a gap (docs/ARCHITECTURE.md §1).
pub trait MemReader {
    /// Read exactly `buf.len()` bytes starting at `addr`.
    fn read_bytes(&self, addr: u64, buf: &mut [u8]) -> Result<()>;

    /// Read a little-endian `u64` (the universal pointer/slot width here).
    fn read_u64(&self, addr: u64) -> Result<u64>;

    /// Read an SSO-encoded Roblox string at `addr` (see module docs).
    fn read_string(&self, addr: u64) -> Result<String>;
}

/// Concrete [`MemReader`] over a `PROCESS_VM_READ` handle.
pub struct Memory {
    handle: HANDLE,
}

// SAFETY: the handle is an immutable kernel-object reference — copying it to
// another thread is sound because `ReadProcessMemory` may be called with the
// same handle from any thread, and the owning `Attachment` keeps both the
// process and the handle alive for the whole session (the CLI joins the
// watch thread before the attachment drops). This is what lets `rbx watch`
// run its poll loop on a background thread.
unsafe impl Send for Memory {}

impl Memory {
    pub fn new(handle: HANDLE) -> Self {
        Self { handle }
    }

    /// The underlying handle (read-only by construction).
    pub fn handle(&self) -> HANDLE {
        self.handle
    }

    /// Sanity-check that the handle actually reads at `addr` (used right
    /// after attach: e.g. the `MZ` header at the module base). Catches
    /// elevation mismatches that `OpenProcess` did not surface.
    pub fn probe(&self, addr: u64) -> Result<()> {
        let mut buf = [0u8; 2];
        self.read_bytes(addr, &mut buf)?;
        Ok(())
    }
}

impl MemReader for Memory {
    fn read_bytes(&self, addr: u64, buf: &mut [u8]) -> Result<()> {
        if buf.is_empty() {
            return Ok(());
        }
        let mut bytes_read: usize = 0;
        // SAFETY: ReadProcessMemory writes only into `buf` (owned by us) and
        // reads from the target process at `addr`. The handle is valid for
        // the lifetime of `self`; the target process is kept alive by the
        // caller (Attachment). Passing the byte-count out-pointer lets us
        // detect partial reads (pages that fault or are freed).
        let result = unsafe {
            ReadProcessMemory(
                self.handle,
                addr as *const std::ffi::c_void,
                buf.as_mut_ptr() as *mut std::ffi::c_void,
                buf.len(),
                Some(std::ptr::addr_of_mut!(bytes_read)),
            )
        };
        result.map_err(|e| Error::Win32 {
            message: format!("ReadProcessMemory(0x{addr:x}, {} bytes): {e}", buf.len()),
        })?;
        if bytes_read != buf.len() {
            return Err(Error::ReadFailed { addr });
        }
        Ok(())
    }

    fn read_u64(&self, addr: u64) -> Result<u64> {
        let mut buf = [0u8; 8];
        self.read_bytes(addr, &mut buf)?;
        Ok(u64::from_le_bytes(buf))
    }

    fn read_string(&self, addr: u64) -> Result<String> {
        if addr < MIN_VALID_PTR {
            // Null or tiny sentinel pointer: treat as empty string.
            return Ok(String::new());
        }
        let length = self.read_u64(addr + 0x10)?;
        if length == 0 {
            return Ok(String::new());
        }
        if length > SSO_MAX_LEN {
            // Garbage sentinel: a real Roblox name is never this long, so we
            // read a freed/recycled object. Callers degrade to "?" markers.
            return Err(Error::ReadFailed { addr });
        }
        if length < SSO_INLINE_CAP {
            let mut buf = [0u8; SSO_INLINE_CAP as usize];
            self.read_bytes(addr, &mut buf)?;
            return Ok(String::from_utf8_lossy(&buf[..length as usize]).into_owned());
        }
        let heap = self.read_u64(addr)?;
        if heap < MIN_VALID_PTR {
            return Err(Error::ReadFailed { addr });
        }
        let mut buf = vec![0u8; length as usize];
        self.read_bytes(heap, &mut buf)?;
        Ok(String::from_utf8_lossy(&buf).into_owned())
    }
}
