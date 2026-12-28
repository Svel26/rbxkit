//! Attach to a running Roblox client: process discovery, read-only handle,
//! main-window detection, and client-version identification.
//!
//! The handle is opened with `PROCESS_VM_READ` **only** — the read-only
//! guarantee of docs/ARCHITECTURE.md §1 is enforced by the OS, not by
//! convention: there is no code path here (or anywhere in the crate) that
//! can ask for write access.
//!
//! `unsafe` in this module is confined to Win32 enumeration calls
//! (ToolHelp snapshots, window enumeration). Each block carries a SAFETY
//! note per docs/DEVELOPMENT.md §4.

use std::path::{Path, PathBuf};

use windows::Win32::Foundation::{CloseHandle, HWND, LPARAM, RECT, TRUE};
use windows::Win32::System::Diagnostics::ToolHelp::{
    CreateToolhelp32Snapshot, Module32FirstW, Module32NextW, Process32FirstW, Process32NextW,
    MODULEENTRY32W, PROCESSENTRY32W, TH32CS_SNAPMODULE, TH32CS_SNAPPROCESS,
};
use windows::Win32::System::Threading::{OpenProcess, PROCESS_VM_READ};
use windows::Win32::UI::WindowsAndMessaging::{
    EnumWindows, GetClassNameW, GetWindowRect, GetWindowTextLengthW, GetWindowTextW,
    GetWindowThreadProcessId, IsWindowVisible,
};

use crate::error::{Error, Result};

/// The process we attach to. Roblox Studio (`RobloxStudioBeta.exe`) is
/// intentionally out of scope for v1 (different memory layout, no game).
pub const ROBLOX_PROCESS: &str = "RobloxPlayerBeta.exe";

/// A top-level window belonging to the Roblox process.
#[derive(Debug, Clone)]
pub struct WindowInfo {
    pub title: String,
    pub class_name: String,
    pub left: i32,
    pub top: i32,
    pub right: i32,
    pub bottom: i32,
}

impl WindowInfo {
    pub fn width(&self) -> i32 {
        self.right - self.left
    }
    pub fn height(&self) -> i32 {
        self.bottom - self.top
    }
}

/// A successful attach: live read-only handle + client identification.
#[derive(Debug)]
pub struct Attachment {
    pub pid: u32,
    pub process_path: PathBuf,
    /// Client version folder name, e.g. `version-52ce6b53b208434f`.
    pub client_version: String,
    /// Base address of `RobloxPlayerBeta.exe` in the target (for RVAs).
    pub module_base: u64,
    /// Main game window, if one was found (headless/launcher states: None).
    pub window: Option<WindowInfo>,
    handle: windows::Win32::Foundation::HANDLE,
}

impl Attachment {
    /// Attach to a running Roblox client.
    ///
    /// If `pid` is `None` and exactly one Roblox process runs, that one is
    /// used; otherwise [`Error::MultipleProcesses`] is returned.
    pub fn attach(pid: Option<u32>) -> Result<Self> {
        let pids = list_roblox_pids()?;
        if pids.is_empty() {
            return Err(Error::NoProcess);
        }
        let pid = match pid {
            Some(wanted) => {
                if pids.contains(&wanted) {
                    wanted
                } else {
                    return Err(Error::Other(format!(
                        "pid {wanted} is not a Roblox process (found: {pids:?})"
                    )));
                }
            }
            None if pids.len() == 1 => pids[0],
            None => return Err(Error::MultipleProcesses { pids }),
        };

        // SAFETY: OpenProcess with PROCESS_VM_READ only. Failure (error 5,
        // access denied) almost always means an elevation mismatch.
        let handle = unsafe { OpenProcess(PROCESS_VM_READ, false, pid) }.map_err(|e| {
            Error::HandleDenied {
                pid,
                message: e.to_string(),
            }
        })?;

        let (process_path, module_base) = module_info(pid)?.ok_or_else(|| Error::NoModule {
            pid,
            module: ROBLOX_PROCESS.to_string(),
        })?;

        let client_version =
            client_version_from_path(&process_path).ok_or_else(|| Error::ClientVersion {
                path: process_path.clone(),
            })?;

        Ok(Self {
            pid,
            process_path,
            client_version,
            module_base,
            window: main_window(pid),
            handle,
        })
    }

    pub fn handle(&self) -> windows::Win32::Foundation::HANDLE {
        self.handle
    }
}

impl Drop for Attachment {
    fn drop(&mut self) {
        // SAFETY: we own this handle and close it exactly once.
        let _ = unsafe { CloseHandle(self.handle) };
    }
}

/// One line of `rbx attach --all` output.
#[derive(Debug, Clone)]
pub struct ProcSummary {
    pub pid: u32,
    pub process_path: Option<PathBuf>,
    pub client_version: Option<String>,
    pub module_base: Option<u64>,
    pub window: Option<WindowInfo>,
}

/// Enumerate every running Roblox client (best effort, no handles opened).
pub fn list_all() -> Result<Vec<ProcSummary>> {
    let pids = list_roblox_pids()?;
    let mut out = Vec::with_capacity(pids.len());
    for pid in pids {
        let info = module_info(pid).ok().flatten();
        out.push(ProcSummary {
            pid,
            process_path: info.as_ref().map(|(p, _)| p.clone()),
            client_version: info.as_ref().and_then(|(p, _)| client_version_from_path(p)),
            module_base: info.map(|(_, base)| base),
            window: main_window(pid),
        });
    }
    Ok(out)
}

/// All PIDs whose executable is `RobloxPlayerBeta.exe`.
pub fn list_roblox_pids() -> Result<Vec<u32>> {
    // SAFETY: snapshot handle is closed before returning; PROCESSENTRY32W is
    // zero-initialised with dwSize set, per the ToolHelp contract.
    let snapshot =
        unsafe { CreateToolhelp32Snapshot(TH32CS_SNAPPROCESS, 0) }.map_err(|e| Error::Win32 {
            message: format!("CreateToolhelp32Snapshot: {e}"),
        })?;
    let mut pids = Vec::new();
    let mut entry: PROCESSENTRY32W = unsafe { std::mem::zeroed() };
    entry.dwSize = std::mem::size_of::<PROCESSENTRY32W>() as u32;
    // SAFETY: entry is valid for the whole loop; NextW returns Err at the
    // end of the snapshot (ERROR_NO_MORE_FILES), which terminates the loop.
    let mut ok = unsafe { Process32FirstW(snapshot, &mut entry) };
    while ok.is_ok() {
        if wide_to_string(&entry.szExeFile).eq_ignore_ascii_case(ROBLOX_PROCESS) {
            pids.push(entry.th32ProcessID);
        }
        entry.dwSize = std::mem::size_of::<PROCESSENTRY32W>() as u32;
        ok = unsafe { Process32NextW(snapshot, &mut entry) };
    }
    // SAFETY: closing our own snapshot handle once.
    let _ = unsafe { CloseHandle(snapshot) };
    Ok(pids)
}

/// `(full path, base address)` of the main module of `pid`, if present.
fn module_info(pid: u32) -> Result<Option<(PathBuf, u64)>> {
    // SAFETY: snapshot handle closed below; MODULEENTRY32W zero-initialised
    // with dwSize set per the ToolHelp contract.
    let snapshot =
        unsafe { CreateToolhelp32Snapshot(TH32CS_SNAPMODULE, pid) }.map_err(|e| Error::Win32 {
            message: format!("CreateToolhelp32Snapshot(modules, {pid}): {e}"),
        })?;
    let mut entry: MODULEENTRY32W = unsafe { std::mem::zeroed() };
    entry.dwSize = std::mem::size_of::<MODULEENTRY32W>() as u32;
    let mut found = None;
    // SAFETY: entry valid for the loop; Module32NextW Err ends iteration.
    let mut ok = unsafe { Module32FirstW(snapshot, &mut entry) };
    while ok.is_ok() {
        if wide_to_string(&entry.szModule).eq_ignore_ascii_case(ROBLOX_PROCESS) {
            found = Some((
                PathBuf::from(wide_to_string(&entry.szExePath)),
                entry.modBaseAddr as usize as u64,
            ));
            break;
        }
        entry.dwSize = std::mem::size_of::<MODULEENTRY32W>() as u32;
        ok = unsafe { Module32NextW(snapshot, &mut entry) };
    }
    // SAFETY: closing our own snapshot handle once.
    let _ = unsafe { CloseHandle(snapshot) };
    Ok(found)
}

/// Extract the `version-<hash>` client identifier from an installed-player
/// path like `...\Roblox\Versions\version-52ce6b53b208434f\RobloxPlayerBeta.exe`.
fn client_version_from_path(path: &Path) -> Option<String> {
    let parent = path.parent()?;
    let name = parent.file_name().and_then(|s| s.to_str())?;
    let hash = name.strip_prefix("version-")?;
    if hash.len() == 16 && hash.chars().all(|c| c.is_ascii_hexdigit()) {
        Some(name.to_string())
    } else {
        None
    }
}

struct WindowScan {
    pid: u32,
    best: Option<(i64, WindowInfo)>,
}

// SAFETY (callback contract): runs on this thread inside EnumWindows; the
// LPARAM points at a WindowScan that outlives the enumeration call.
unsafe extern "system" fn window_enum_proc(
    hwnd: HWND,
    lparam: LPARAM,
) -> windows::Win32::Foundation::BOOL {
    let scan = &mut *(lparam.0 as *mut WindowScan);
    let mut pid: u32 = 0;
    // SAFETY: hwnd is a valid top-level window supplied by the OS.
    unsafe { GetWindowThreadProcessId(hwnd, Some(std::ptr::addr_of_mut!(pid))) };
    if pid != scan.pid {
        return TRUE;
    }
    // SAFETY: pure queries on a valid hwnd.
    let visible = unsafe { IsWindowVisible(hwnd) };
    if visible.0 == 0 {
        return TRUE;
    }
    let mut rect = RECT {
        left: 0,
        top: 0,
        right: 0,
        bottom: 0,
    };
    if unsafe { GetWindowRect(hwnd, &mut rect) }.is_err() {
        return TRUE;
    }
    let area = i64::from(rect.right - rect.left) * i64::from(rect.bottom - rect.top);
    if area <= 0 {
        return TRUE;
    }
    let title_len = unsafe { GetWindowTextLengthW(hwnd) };
    let title = if title_len > 0 {
        let mut buf = vec![0u16; title_len as usize + 1];
        unsafe { GetWindowTextW(hwnd, &mut buf) };
        wide_to_string(&buf)
    } else {
        String::new()
    };
    let mut class_buf = [0u16; 256];
    let class_len = unsafe { GetClassNameW(hwnd, &mut class_buf) };
    let class_name = if class_len > 0 {
        wide_to_string(&class_buf)
    } else {
        String::new()
    };
    let info = WindowInfo {
        title,
        class_name,
        left: rect.left,
        top: rect.top,
        right: rect.right,
        bottom: rect.bottom,
    };
    let keep = match &scan.best {
        Some((best_area, _)) => area > *best_area,
        None => true,
    };
    if keep {
        scan.best = Some((area, info));
    }
    TRUE
}

/// The largest visible top-level window of `pid` (the game window).
fn main_window(pid: u32) -> Option<WindowInfo> {
    let mut scan = WindowScan { pid, best: None };
    // SAFETY: EnumWindows invokes window_enum_proc on this thread with our
    // LPARAM; the callback only reads/writes `scan`, which outlives the call.
    let _ = unsafe {
        EnumWindows(
            Some(window_enum_proc),
            LPARAM(std::ptr::addr_of_mut!(scan) as isize),
        )
    };
    scan.best.map(|(_, info)| info)
}

/// NUL-terminated UTF-16 buffer → String.
fn wide_to_string(buf: &[u16]) -> String {
    let end = buf.iter().position(|&c| c == 0).unwrap_or(buf.len());
    String::from_utf16_lossy(&buf[..end])
}
