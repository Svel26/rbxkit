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
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, OnceLock};

use windows::Win32::Foundation::{CloseHandle, BOOL, HANDLE, HWND, LPARAM, POINT, RECT, TRUE};
use windows::Win32::Graphics::Gdi::ClientToScreen;
use windows::Win32::System::Console::{SetConsoleCtrlHandler, CTRL_BREAK_EVENT, CTRL_C_EVENT};
use windows::Win32::System::Diagnostics::ToolHelp::{
    CreateToolhelp32Snapshot, Module32FirstW, Module32NextW, Process32FirstW, Process32NextW,
    MODULEENTRY32W, PROCESSENTRY32W, TH32CS_SNAPMODULE, TH32CS_SNAPPROCESS,
};
use windows::Win32::System::Threading::{
    AttachThreadInput, GetCurrentThreadId, OpenProcess, PROCESS_VM_READ,
};
use windows::Win32::UI::WindowsAndMessaging::{
    BringWindowToTop, EnumWindows, GetClassNameW, GetClientRect, GetForegroundWindow,
    GetWindowRect, GetWindowTextLengthW, GetWindowTextW, GetWindowThreadProcessId, IsIconic,
    IsWindowVisible, SetForegroundWindow, ShowWindow, SW_RESTORE, SW_SHOW,
};

use crate::error::{Error, Result};

/// RAII wrapper around a read-only (`PROCESS_VM_READ`) process handle.
///
/// Sharing this via `Arc<OwnedHandle>` guarantees the kernel handle stays
/// alive for as long as any [`crate::memory::Memory`] reader exists and is
/// closed exactly once when the last owner drops.
#[derive(Debug)]
pub struct OwnedHandle(HANDLE);

// SAFETY: A `PROCESS_VM_READ` handle is an immutable kernel-object reference;
// `ReadProcessMemory` is safe to invoke concurrently on the same handle from
// multiple threads, and `OwnedHandle` closes it only in `Drop` when no other
// owner exists.
unsafe impl Send for OwnedHandle {}
unsafe impl Sync for OwnedHandle {}

impl OwnedHandle {
    pub(crate) fn raw(&self) -> HANDLE {
        self.0
    }
}

impl Drop for OwnedHandle {
    fn drop(&mut self) {
        // SAFETY: we own this handle and close it exactly once.
        let _ = unsafe { CloseHandle(self.0) };
    }
}

/// The process we attach to. Roblox Studio (`RobloxStudioBeta.exe`) is
/// intentionally out of scope for v1 (different memory layout, no game).
pub const ROBLOX_PROCESS: &str = "RobloxPlayerBeta.exe";

/// A top-level window belonging to the Roblox process.
#[derive(Debug, Clone)]
pub struct WindowInfo {
    hwnd: isize,
    pub title: String,
    pub class_name: String,
    pub left: i32,
    pub top: i32,
    pub right: i32,
    pub bottom: i32,
    pub client_left: i32,
    pub client_top: i32,
    pub client_right: i32,
    pub client_bottom: i32,
}

impl WindowInfo {
    pub fn hwnd_raw(&self) -> isize {
        self.hwnd
    }

    pub(crate) fn hwnd(&self) -> HWND {
        HWND(self.hwnd as *mut std::ffi::c_void)
    }

    pub fn width(&self) -> i32 {
        self.right - self.left
    }

    pub fn height(&self) -> i32 {
        self.bottom - self.top
    }

    pub fn client_width(&self) -> i32 {
        self.client_right - self.client_left
    }

    pub fn client_height(&self) -> i32 {
        self.client_bottom - self.client_top
    }
}

/// Whether `window` is currently the foreground window.
pub fn is_focused(window: &WindowInfo) -> bool {
    // SAFETY: GetForegroundWindow takes no pointers and returns a handle or null.
    unsafe { GetForegroundWindow() == window.hwnd() }
}

/// Restore (if minimized) and bring `window` to the foreground.
pub fn focus_window(window: &WindowInfo) -> Result<()> {
    let hwnd = window.hwnd();
    // SAFETY: pure Win32 calls on a window handle returned by EnumWindows.
    unsafe {
        if IsIconic(hwnd).as_bool() {
            let _ = ShowWindow(hwnd, SW_RESTORE);
        } else {
            let _ = ShowWindow(hwnd, SW_SHOW);
        }
        if SetForegroundWindow(hwnd).as_bool() || GetForegroundWindow() == hwnd {
            return Ok(());
        }

        // Standard Win32 fallback when invoked from a non-foreground shell/IDE.
        let cur_tid = GetCurrentThreadId();
        let fg_hwnd = GetForegroundWindow();
        let fg_tid = if !fg_hwnd.0.is_null() {
            GetWindowThreadProcessId(fg_hwnd, None)
        } else {
            0
        };
        let target_tid = GetWindowThreadProcessId(hwnd, None);
        let attached_fg =
            fg_tid != 0 && fg_tid != cur_tid && AttachThreadInput(cur_tid, fg_tid, true).as_bool();
        let attached_target = target_tid != 0
            && target_tid != cur_tid
            && target_tid != fg_tid
            && AttachThreadInput(cur_tid, target_tid, true).as_bool();

        let _ = BringWindowToTop(hwnd);
        let set_ok = SetForegroundWindow(hwnd).as_bool();

        if attached_target {
            let _ = AttachThreadInput(cur_tid, target_tid, false);
        }
        if attached_fg {
            let _ = AttachThreadInput(cur_tid, fg_tid, false);
        }

        if set_ok || GetForegroundWindow() == hwnd {
            return Ok(());
        }
        Err(Error::Win32 {
            message: "SetForegroundWindow returned false".to_string(),
        })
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
    handle: Arc<OwnedHandle>,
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
        // access denied) almost always means an elevation mismatch. Wrap in
        // OwnedHandle immediately so subsequent fallible checks cannot leak it.
        let raw_handle = unsafe { OpenProcess(PROCESS_VM_READ, false, pid) }.map_err(|e| {
            Error::HandleDenied {
                pid,
                message: e.to_string(),
            }
        })?;
        let handle = Arc::new(OwnedHandle(raw_handle));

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

    pub fn handle(&self) -> Arc<OwnedHandle> {
        Arc::clone(&self.handle)
    }
}

static CTRL_C_FLAG: OnceLock<Mutex<Option<Arc<AtomicBool>>>> = OnceLock::new();
static CTRL_C_INSTALLED: OnceLock<bool> = OnceLock::new();

// SAFETY (callback contract): invoked by the OS on a dedicated console-ctrl
// thread. Only locks a small mutex to flip the registered AtomicBool; never
// panics or performs blocking I/O.
unsafe extern "system" fn console_ctrl_handler(ctrl_type: u32) -> BOOL {
    if ctrl_type == CTRL_C_EVENT || ctrl_type == CTRL_BREAK_EVENT {
        if let Some(slot) = CTRL_C_FLAG.get() {
            if let Ok(guard) = slot.lock() {
                if let Some(flag) = guard.as_ref() {
                    flag.store(true, Ordering::Relaxed);
                }
            }
        }
        return TRUE;
    }
    BOOL(0)
}

/// Register `stop` to be set to `true` on Ctrl-C / Ctrl-Break.
pub fn install_ctrl_c_handler(stop: Arc<AtomicBool>) -> Result<()> {
    let slot = CTRL_C_FLAG.get_or_init(|| Mutex::new(None));
    if let Ok(mut guard) = slot.lock() {
        *guard = Some(stop);
    }
    if CTRL_C_INSTALLED.get().is_none() {
        // SAFETY: `console_ctrl_handler` matches the Win32 `PHANDLER_ROUTINE`
        // signature and only accesses static synchronized state.
        unsafe { SetConsoleCtrlHandler(Some(console_ctrl_handler), true) }.map_err(|e| {
            Error::Win32 {
                message: format!("SetConsoleCtrlHandler: {e}"),
            }
        })?;
        let _ = CTRL_C_INSTALLED.set(true);
    }
    Ok(())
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
    let mut crect = RECT {
        left: 0,
        top: 0,
        right: 0,
        bottom: 0,
    };
    let mut origin = POINT { x: 0, y: 0 };
    let (client_left, client_top, client_right, client_bottom) =
        if unsafe { GetClientRect(hwnd, &mut crect) }.is_ok()
            && unsafe { ClientToScreen(hwnd, &mut origin) }.as_bool()
            && crect.right > crect.left
            && crect.bottom > crect.top
        {
            (
                origin.x,
                origin.y,
                origin.x + (crect.right - crect.left),
                origin.y + (crect.bottom - crect.top),
            )
        } else {
            (rect.left, rect.top, rect.right, rect.bottom)
        };
    let info = WindowInfo {
        hwnd: hwnd.0 as isize,
        title,
        class_name,
        left: rect.left,
        top: rect.top,
        right: rect.right,
        bottom: rect.bottom,
        client_left,
        client_top,
        client_right,
        client_bottom,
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

/// Re-query the live screen/client rectangles for an existing [`WindowInfo`].
///
/// Returns `None` if the HWND is no longer valid or has zero/negative area.
pub fn refresh_window(window: &WindowInfo) -> Option<WindowInfo> {
    let hwnd = window.hwnd();
    let mut rect = RECT {
        left: 0,
        top: 0,
        right: 0,
        bottom: 0,
    };
    // SAFETY: pure Win32 queries on a previously enumerated HWND; errors are
    // handled cleanly by returning `None`.
    if unsafe { GetWindowRect(hwnd, &mut rect) }.is_err() {
        return None;
    }
    let area = i64::from(rect.right - rect.left) * i64::from(rect.bottom - rect.top);
    if area <= 0 {
        return None;
    }
    let mut crect = RECT {
        left: 0,
        top: 0,
        right: 0,
        bottom: 0,
    };
    let mut origin = POINT { x: 0, y: 0 };
    let (client_left, client_top, client_right, client_bottom) =
        if unsafe { GetClientRect(hwnd, &mut crect) }.is_ok()
            && unsafe { ClientToScreen(hwnd, &mut origin) }.as_bool()
            && crect.right > crect.left
            && crect.bottom > crect.top
        {
            (
                origin.x,
                origin.y,
                origin.x + (crect.right - crect.left),
                origin.y + (crect.bottom - crect.top),
            )
        } else {
            (rect.left, rect.top, rect.right, rect.bottom)
        };
    Some(WindowInfo {
        hwnd: window.hwnd,
        title: window.title.clone(),
        class_name: window.class_name.clone(),
        left: rect.left,
        top: rect.top,
        right: rect.right,
        bottom: rect.bottom,
        client_left,
        client_top,
        client_right,
        client_bottom,
    })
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
