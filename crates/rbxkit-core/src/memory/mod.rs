//! Read-only access to the Roblox client's virtual memory.
//!
//! Together with [`crate::attach`], this module forms the crate's Win32 FFI
//! `unsafe` boundary (docs/DEVELOPMENT.md §4). The process handle is opened
//! with `PROCESS_VM_READ` only (see [`crate::attach`]), so the OS itself
//! enforces the read-only guarantee: no code path in this crate can write to
//! the target.
//!
//! String layout (MSVC SSO `std::string`, from the
//! FedoraV3/roblox-external-sdk reference):
//!
//! ```text
//! +0x00  union { char inline_buf[0x10]; char* heap_ptr; }
//! +0x10  size_t length
//! +0x18  size_t capacity
//! ```
//!
//! On MSVC `std::string`, `capacity < 0x10` (at `+0x18`) means the bytes live
//! inline at `+0x00`; if `capacity >= 0x10`, `+0x00` is a heap pointer even
//! when `length` later shrinks below `0x10`. A `length` above [`SSO_MAX_LEN`]
//! means we read a garbage pointer (sentinel), not a real string.

use std::sync::Arc;

use windows::Win32::System::Diagnostics::Debug::ReadProcessMemory;

use crate::attach::OwnedHandle;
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
    fn read_u64(&self, addr: u64) -> Result<u64> {
        let mut buf = [0u8; 8];
        self.read_bytes(addr, &mut buf)?;
        Ok(u64::from_le_bytes(buf))
    }

    /// Read an MSVC SSO-encoded Roblox string at `addr` (see module docs).
    fn read_string(&self, addr: u64) -> Result<String> {
        if addr < MIN_VALID_PTR {
            // Null or tiny sentinel pointer: treat as empty string.
            return Ok(String::new());
        }
        let mut hdr = [0u8; 0x20];
        self.read_bytes(addr, &mut hdr)?;
        let length = u64::from_le_bytes(hdr[0x10..0x18].try_into().expect("8-byte slice"));
        let capacity = u64::from_le_bytes(hdr[0x18..0x20].try_into().expect("8-byte slice"));
        if length == 0 {
            return Ok(String::new());
        }
        if length > SSO_MAX_LEN {
            // Garbage sentinel: a real Roblox name is never this long, so we
            // read a freed/recycled object. Callers degrade to "?" markers.
            return Err(Error::ReadFailed { addr });
        }
        if capacity < SSO_INLINE_CAP && length < SSO_INLINE_CAP {
            return Ok(String::from_utf8_lossy(&hdr[..length as usize]).into_owned());
        }
        let heap = u64::from_le_bytes(hdr[0x00..0x08].try_into().expect("8-byte slice"));
        if heap < MIN_VALID_PTR {
            return Err(Error::ReadFailed { addr });
        }
        let mut buf = vec![0u8; length as usize];
        self.read_bytes(heap, &mut buf)?;
        Ok(String::from_utf8_lossy(&buf).into_owned())
    }
}

/// Concrete [`MemReader`] over an `Arc`-owned `PROCESS_VM_READ` handle.
///
/// Automatically `Send + Sync` via [`Arc<OwnedHandle>`] — no manual `unsafe
/// impl` needed, and the handle stays valid even if [`Memory`] outlives the
/// originating [`crate::attach::Attachment`].
#[derive(Clone, Debug)]
pub struct Memory {
    handle: Arc<OwnedHandle>,
}

impl Memory {
    pub fn new(handle: Arc<OwnedHandle>) -> Self {
        Self { handle }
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
        // reads from the target process at `addr`. The `Arc<OwnedHandle>`
        // keeps the handle valid for the lifetime of `self`. Passing the
        // byte-count out-pointer lets us detect partial reads (pages that
        // fault or are freed).
        let result = unsafe {
            ReadProcessMemory(
                self.handle.raw(),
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
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::BTreeMap;

    #[derive(Default)]
    struct LocalMem {
        regions: BTreeMap<u64, Vec<u8>>,
    }

    impl LocalMem {
        fn insert(&mut self, addr: u64, bytes: Vec<u8>) {
            self.regions.insert(addr, bytes);
        }

        fn write_hdr(addr: u64, prefix: &[u8], len: u64, cap: u64) -> Vec<u8> {
            let mut hdr = vec![0u8; 0x20];
            hdr[..prefix.len()].copy_from_slice(prefix);
            hdr[0x10..0x18].copy_from_slice(&len.to_le_bytes());
            hdr[0x18..0x20].copy_from_slice(&cap.to_le_bytes());
            let _ = addr;
            hdr
        }
    }

    impl MemReader for LocalMem {
        fn read_bytes(&self, addr: u64, buf: &mut [u8]) -> Result<()> {
            let (start, region) = self
                .regions
                .range(..=addr)
                .next_back()
                .ok_or(Error::ReadFailed { addr })?;
            let off = (addr - *start) as usize;
            if off + buf.len() > region.len() {
                return Err(Error::ReadFailed { addr });
            }
            buf.copy_from_slice(&region[off..off + buf.len()]);
            Ok(())
        }
    }

    #[test]
    fn read_string_inline_when_capacity_small() {
        let mut mem = LocalMem::default();
        mem.insert(0x10_0000, LocalMem::write_hdr(0x10_0000, b"Part", 4, 15));
        assert_eq!(mem.read_string(0x10_0000).unwrap(), "Part");
    }

    #[test]
    fn read_string_heap_when_length_large() {
        let mut mem = LocalMem::default();
        let text = b"VeryLongInstanceName";
        mem.insert(0x20_0000, text.to_vec());
        mem.insert(
            0x10_0000,
            LocalMem::write_hdr(
                0x10_0000,
                &0x20_0000u64.to_le_bytes(),
                text.len() as u64,
                31,
            ),
        );
        assert_eq!(mem.read_string(0x10_0000).unwrap(), "VeryLongInstanceName");
    }

    #[test]
    fn read_string_follows_heap_when_shrunk_below_inline_cap() {
        let mut mem = LocalMem::default();
        mem.insert(0x20_0000, b"short".to_vec());
        // length = 5 (< 16), capacity = 31 (>= 16): MSVC keeps it on the heap.
        mem.insert(
            0x10_0000,
            LocalMem::write_hdr(0x10_0000, &0x20_0000u64.to_le_bytes(), 5, 31),
        );
        assert_eq!(mem.read_string(0x10_0000).unwrap(), "short");
    }

    #[test]
    fn read_string_handles_null_empty_and_garbage() {
        let mut mem = LocalMem::default();
        assert_eq!(mem.read_string(0).unwrap(), "");
        mem.insert(0x10_0000, LocalMem::write_hdr(0x10_0000, b"", 0, 15));
        assert_eq!(mem.read_string(0x10_0000).unwrap(), "");
        mem.insert(0x10_0100, LocalMem::write_hdr(0x10_0100, b"", 0x101, 0x200));
        assert!(matches!(
            mem.read_string(0x10_0100),
            Err(Error::ReadFailed { addr: 0x10_0100 })
        ));
    }
}
