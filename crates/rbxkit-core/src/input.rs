//! OS-level keyboard and mouse input (docs/ARCHITECTURE.md §3.8).
//!
//! - Foreground mode (default): `SendInput` with DirectInput-style scancodes.
//! - Background mode (`--bg`): `PostMessageW` to the target HWND.
//!
//! Win32 FFI `unsafe` is confined to the send/post helpers with `SAFETY` notes.

use std::sync::atomic::{AtomicU64, Ordering};
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use windows::Win32::Foundation::{LPARAM, WPARAM};
use windows::Win32::UI::Input::KeyboardAndMouse::{
    SendInput, INPUT, INPUT_0, INPUT_KEYBOARD, INPUT_MOUSE, KEYBDINPUT, KEYEVENTF_EXTENDEDKEY,
    KEYEVENTF_KEYUP, KEYEVENTF_SCANCODE, MOUSEEVENTF_ABSOLUTE, MOUSEEVENTF_LEFTDOWN,
    MOUSEEVENTF_LEFTUP, MOUSEEVENTF_MIDDLEDOWN, MOUSEEVENTF_MIDDLEUP, MOUSEEVENTF_MOVE,
    MOUSEEVENTF_RIGHTDOWN, MOUSEEVENTF_RIGHTUP, MOUSEEVENTF_VIRTUALDESK, MOUSEEVENTF_WHEEL,
    MOUSEINPUT, MOUSE_EVENT_FLAGS, VIRTUAL_KEY,
};
use windows::Win32::UI::WindowsAndMessaging::{
    GetSystemMetrics, PostMessageW, SM_CXVIRTUALSCREEN, SM_CYVIRTUALSCREEN, SM_XVIRTUALSCREEN,
    SM_YVIRTUALSCREEN, WM_KEYDOWN, WM_KEYUP, WM_LBUTTONDOWN, WM_LBUTTONUP, WM_MBUTTONDOWN,
    WM_MBUTTONUP, WM_MOUSEMOVE, WM_MOUSEWHEEL, WM_RBUTTONDOWN, WM_RBUTTONUP,
};

use crate::attach::WindowInfo;
use crate::error::{Error, Result};

/// Input backend mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum InputMode {
    Foreground,
    Background,
}

/// Mouse button.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MouseButton {
    Left,
    Right,
    Middle,
}

/// Keyboard key descriptor (virtual-key code + US Set-1 scancode).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct KeySpec {
    pub vk: u16,
    pub scancode: u16,
    pub extended: bool,
}

/// Parse a mouse button name (`left`/`lmb`, `right`/`rmb`, `middle`/`mmb`).
pub fn parse_mouse_button(name: &str) -> Result<MouseButton> {
    match name.trim().to_ascii_lowercase().as_str() {
        "left" | "l" | "lmb" | "1" => Ok(MouseButton::Left),
        "right" | "r" | "rmb" | "2" => Ok(MouseButton::Right),
        "middle" | "m" | "mmb" | "3" => Ok(MouseButton::Middle),
        other => Err(Error::BadArguments {
            message: format!("unknown mouse button '{other}' — expected left, right, or middle"),
        }),
    }
}

/// Parse a human key name (e.g. `W`, `Space`, `F1`, `LShift`, `Left`) into a
/// [`KeySpec`] carrying its virtual key and US Set-1 scancode.
pub fn parse_key(name: &str) -> Result<KeySpec> {
    let upper = name.trim().to_ascii_uppercase();
    let k = |vk: u16, scancode: u16, extended: bool| KeySpec {
        vk,
        scancode,
        extended,
    };
    let spec = match upper.as_str() {
        // Letters
        "A" => k(0x41, 0x1E, false),
        "B" => k(0x42, 0x30, false),
        "C" => k(0x43, 0x2E, false),
        "D" => k(0x44, 0x20, false),
        "E" => k(0x45, 0x12, false),
        "F" => k(0x46, 0x21, false),
        "G" => k(0x47, 0x22, false),
        "H" => k(0x48, 0x23, false),
        "I" => k(0x49, 0x17, false),
        "J" => k(0x4A, 0x24, false),
        "K" => k(0x4B, 0x25, false),
        "L" => k(0x4C, 0x26, false),
        "M" => k(0x4D, 0x32, false),
        "N" => k(0x4E, 0x31, false),
        "O" => k(0x4F, 0x18, false),
        "P" => k(0x50, 0x19, false),
        "Q" => k(0x51, 0x10, false),
        "R" => k(0x52, 0x13, false),
        "S" => k(0x53, 0x1F, false),
        "T" => k(0x54, 0x14, false),
        "U" => k(0x55, 0x16, false),
        "V" => k(0x56, 0x2F, false),
        "W" => k(0x57, 0x11, false),
        "X" => k(0x58, 0x2D, false),
        "Y" => k(0x59, 0x15, false),
        "Z" => k(0x5A, 0x2C, false),
        // Digits
        "1" => k(0x31, 0x02, false),
        "2" => k(0x32, 0x03, false),
        "3" => k(0x33, 0x04, false),
        "4" => k(0x34, 0x05, false),
        "5" => k(0x35, 0x06, false),
        "6" => k(0x36, 0x07, false),
        "7" => k(0x37, 0x08, false),
        "8" => k(0x38, 0x09, false),
        "9" => k(0x39, 0x0A, false),
        "0" => k(0x30, 0x0B, false),
        // Function keys
        "F1" => k(0x70, 0x3B, false),
        "F2" => k(0x71, 0x3C, false),
        "F3" => k(0x72, 0x3D, false),
        "F4" => k(0x73, 0x3E, false),
        "F5" => k(0x74, 0x3F, false),
        "F6" => k(0x75, 0x40, false),
        "F7" => k(0x76, 0x41, false),
        "F8" => k(0x77, 0x42, false),
        "F9" => k(0x78, 0x43, false),
        "F10" => k(0x79, 0x44, false),
        "F11" => k(0x7A, 0x57, false),
        "F12" => k(0x7B, 0x58, false),
        // Controls & modifiers
        "SPACE" => k(0x20, 0x39, false),
        "ENTER" | "RETURN" => k(0x0D, 0x1C, false),
        "TAB" => k(0x09, 0x0F, false),
        "ESC" | "ESCAPE" => k(0x1B, 0x01, false),
        "BACKSPACE" | "BS" => k(0x08, 0x0E, false),
        "SHIFT" | "LSHIFT" => k(0xA0, 0x2A, false),
        "RSHIFT" => k(0xA1, 0x36, false),
        "CTRL" | "LCTRL" | "CONTROL" => k(0xA2, 0x1D, false),
        "RCTRL" => k(0xA3, 0x1D, true),
        "ALT" | "LALT" => k(0xA4, 0x38, false),
        "RALT" => k(0xA5, 0x38, true),
        // Navigation (extended keys)
        "UP" => k(0x26, 0x48, true),
        "DOWN" => k(0x28, 0x50, true),
        "LEFT" => k(0x25, 0x4B, true),
        "RIGHT" => k(0x27, 0x4D, true),
        "HOME" => k(0x24, 0x47, true),
        "END" => k(0x23, 0x4F, true),
        "PAGEUP" | "PGUP" => k(0x21, 0x49, true),
        "PAGEDOWN" | "PGDN" => k(0x22, 0x51, true),
        "INSERT" | "INS" => k(0x2D, 0x52, true),
        "DELETE" | "DEL" => k(0x2E, 0x53, true),
        // Punctuation
        "-" | "MINUS" => k(0xBD, 0x0C, false),
        "=" | "EQUALS" => k(0xBB, 0x0D, false),
        "[" | "LBRACKET" => k(0xDB, 0x1A, false),
        "]" | "RBRACKET" => k(0xDD, 0x1B, false),
        ";" | "SEMICOLON" => k(0xBA, 0x27, false),
        "'" | "APOSTROPHE" => k(0xDE, 0x28, false),
        "`" | "GRAVE" | "TILDE" => k(0xC0, 0x29, false),
        "\\" | "BACKSLASH" => k(0xDC, 0x2B, false),
        "," | "COMMA" => k(0xBC, 0x33, false),
        "." | "PERIOD" => k(0xBE, 0x34, false),
        "/" | "SLASH" => k(0xBF, 0x35, false),
        _ => {
            return Err(Error::BadArguments {
                message: format!("unknown key '{name}'"),
            })
        }
    };
    Ok(spec)
}

/// Add uniform random jitter in `0..=jitter_ms` to `base_ms`.
pub fn jitter_delay(base_ms: u64, jitter_ms: u64) -> Duration {
    if jitter_ms == 0 {
        return Duration::from_millis(base_ms);
    }
    static RNG_STATE: AtomicU64 = AtomicU64::new(0);
    let seed = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_nanos() as u64)
        .unwrap_or(0x9E37_79B9_7F4A_7C15);
    let mut x = RNG_STATE.load(Ordering::Relaxed);
    if x == 0 {
        x = seed ^ 0xA076_1D64_78BD_642F;
    }
    x ^= x << 13;
    x ^= x >> 7;
    x ^= x << 17;
    RNG_STATE.store(x, Ordering::Relaxed);
    Duration::from_millis(base_ms + (x % (jitter_ms + 1)))
}

/// Normalize desktop coordinates `(x, y)` into `0..=65535` across the virtual screen.
pub fn normalize_virtual_desktop(x: i32, y: i32, vx: i32, vy: i32, vw: i32, vh: i32) -> (i32, i32) {
    let w = (vw - 1).max(1) as i64;
    let h = (vh - 1).max(1) as i64;
    let nx = ((i64::from(x) - i64::from(vx)) * 65535 + w / 2) / w;
    let ny = ((i64::from(y) - i64::from(vy)) * 65535 + h / 2) / h;
    (nx.clamp(0, 65535) as i32, ny.clamp(0, 65535) as i32)
}

/// Build the Win32 `LPARAM` for `WM_KEYDOWN` / `WM_KEYUP`.
pub fn key_lparam(scancode: u16, extended: bool, is_up: bool) -> isize {
    let mut lp: u32 = 1; // repeat count = 1
    lp |= u32::from(scancode) << 16;
    if extended {
        lp |= 1 << 24;
    }
    if is_up {
        lp |= 1 << 30; // previous key state = down
        lp |= 1 << 31; // transition state = up
    }
    lp as isize
}

fn send_inputs(inputs: &[INPUT]) -> Result<()> {
    // SAFETY: `inputs` is a valid contiguous slice of initialized `INPUT` structs.
    let sent = unsafe { SendInput(inputs, std::mem::size_of::<INPUT>() as i32) };
    if sent != inputs.len() as u32 {
        return Err(Error::Win32 {
            message: format!("SendInput sent {sent}/{} events", inputs.len()),
        });
    }
    Ok(())
}

fn key_input(key: KeySpec, is_up: bool) -> INPUT {
    let mut flags = KEYEVENTF_SCANCODE;
    if key.extended {
        flags |= KEYEVENTF_EXTENDEDKEY;
    }
    if is_up {
        flags |= KEYEVENTF_KEYUP;
    }
    INPUT {
        r#type: INPUT_KEYBOARD,
        Anonymous: INPUT_0 {
            ki: KEYBDINPUT {
                wVk: VIRTUAL_KEY(0),
                wScan: key.scancode,
                dwFlags: flags,
                time: 0,
                dwExtraInfo: 0,
            },
        },
    }
}

/// Send a foreground key-down event using DirectInput scancodes.
pub fn key_down(key: KeySpec) -> Result<()> {
    send_inputs(&[key_input(key, false)])
}

/// Send a foreground key-up event using DirectInput scancodes.
pub fn key_up(key: KeySpec) -> Result<()> {
    send_inputs(&[key_input(key, true)])
}

/// Press and hold `key` for `hold_ms` (+ optional jitter) in foreground mode.
pub fn key_press(key: KeySpec, hold_ms: u64, jitter_ms: u64) -> Result<()> {
    key_down(key)?;
    std::thread::sleep(jitter_delay(hold_ms, jitter_ms));
    key_up(key)
}

/// Move cursor to absolute desktop coordinates `(x, y)`.
pub fn move_to(x: i32, y: i32) -> Result<()> {
    // SAFETY: GetSystemMetrics takes integer constants and has no preconditions.
    let (vx, vy, vw, vh) = unsafe {
        (
            GetSystemMetrics(SM_XVIRTUALSCREEN),
            GetSystemMetrics(SM_YVIRTUALSCREEN),
            GetSystemMetrics(SM_CXVIRTUALSCREEN),
            GetSystemMetrics(SM_CYVIRTUALSCREEN),
        )
    };
    let (nx, ny) = normalize_virtual_desktop(x, y, vx, vy, vw, vh);
    let inp = INPUT {
        r#type: INPUT_MOUSE,
        Anonymous: INPUT_0 {
            mi: MOUSEINPUT {
                dx: nx,
                dy: ny,
                mouseData: 0,
                dwFlags: MOUSEEVENTF_MOVE | MOUSEEVENTF_ABSOLUTE | MOUSEEVENTF_VIRTUALDESK,
                time: 0,
                dwExtraInfo: 0,
            },
        },
    };
    send_inputs(&[inp])
}

/// Move cursor by a relative delta `(dx, dy)`.
pub fn move_rel(dx: i32, dy: i32) -> Result<()> {
    let inp = INPUT {
        r#type: INPUT_MOUSE,
        Anonymous: INPUT_0 {
            mi: MOUSEINPUT {
                dx,
                dy,
                mouseData: 0,
                dwFlags: MOUSEEVENTF_MOVE,
                time: 0,
                dwExtraInfo: 0,
            },
        },
    };
    send_inputs(&[inp])
}

fn mouse_button_flags(button: MouseButton) -> (MOUSE_EVENT_FLAGS, MOUSE_EVENT_FLAGS) {
    match button {
        MouseButton::Left => (MOUSEEVENTF_LEFTDOWN, MOUSEEVENTF_LEFTUP),
        MouseButton::Right => (MOUSEEVENTF_RIGHTDOWN, MOUSEEVENTF_RIGHTUP),
        MouseButton::Middle => (MOUSEEVENTF_MIDDLEDOWN, MOUSEEVENTF_MIDDLEUP),
    }
}

fn mouse_button_input(flags: MOUSE_EVENT_FLAGS) -> INPUT {
    INPUT {
        r#type: INPUT_MOUSE,
        Anonymous: INPUT_0 {
            mi: MOUSEINPUT {
                dx: 0,
                dy: 0,
                mouseData: 0,
                dwFlags: flags,
                time: 0,
                dwExtraInfo: 0,
            },
        },
    }
}

/// Move cursor to `(x, y)` and nudge 1px so Roblox UI hover hit-tests fire
/// before a button-down event.
pub(crate) fn hover_for_click(x: i32, y: i32) -> Result<()> {
    move_to(x, y)?;
    std::thread::sleep(Duration::from_millis(20));
    move_rel(1, 0)?;
    std::thread::sleep(Duration::from_millis(20));
    Ok(())
}

/// Send a foreground mouse button-down event at the current cursor position.
pub fn mouse_down(button: MouseButton) -> Result<()> {
    let (down_flag, _) = mouse_button_flags(button);
    send_inputs(&[mouse_button_input(down_flag)])
}

/// Send a foreground mouse button-up event at the current cursor position.
pub fn mouse_up(button: MouseButton) -> Result<()> {
    let (_, up_flag) = mouse_button_flags(button);
    send_inputs(&[mouse_button_input(up_flag)])
}

/// Click `button` at desktop coordinates `(x, y)` in foreground mode.
pub fn click(button: MouseButton, x: i32, y: i32, hold_ms: u64, jitter_ms: u64) -> Result<()> {
    hover_for_click(x, y)?;
    mouse_down(button)?;
    std::thread::sleep(jitter_delay(hold_ms.max(20), jitter_ms));
    mouse_up(button)
}

/// Scroll the mouse wheel by `delta` (multiples of 120 = one notch).
pub fn wheel(delta: i32) -> Result<()> {
    let inp = INPUT {
        r#type: INPUT_MOUSE,
        Anonymous: INPUT_0 {
            mi: MOUSEINPUT {
                dx: 0,
                dy: 0,
                mouseData: delta as u32,
                dwFlags: MOUSEEVENTF_WHEEL,
                time: 0,
                dwExtraInfo: 0,
            },
        },
    };
    send_inputs(&[inp])
}

fn post_msg(window: &WindowInfo, msg: u32, wparam: usize, lparam: isize) -> Result<()> {
    // SAFETY: PostMessageW posts asynchronously to the target HWND.
    unsafe { PostMessageW(window.hwnd(), msg, WPARAM(wparam), LPARAM(lparam)) }.map_err(|e| {
        Error::Win32 {
            message: format!("PostMessageW(0x{msg:x}): {e}"),
        }
    })
}

fn pack_coords(x: i32, y: i32) -> isize {
    let lx = (x as i16 as u16) as u32;
    let ly = (y as i16 as u16) as u32;
    (lx | (ly << 16)) as isize
}

/// Send a background key-down event via `PostMessageW`.
pub fn bg_key_down(window: &WindowInfo, key: KeySpec) -> Result<()> {
    post_msg(
        window,
        WM_KEYDOWN,
        usize::from(key.vk),
        key_lparam(key.scancode, key.extended, false),
    )
}

/// Send a background key-up event via `PostMessageW`.
pub fn bg_key_up(window: &WindowInfo, key: KeySpec) -> Result<()> {
    post_msg(
        window,
        WM_KEYUP,
        usize::from(key.vk),
        key_lparam(key.scancode, key.extended, true),
    )
}

/// Press and hold `key` via `PostMessageW` (background mode).
pub fn bg_key_press(window: &WindowInfo, key: KeySpec, hold_ms: u64, jitter_ms: u64) -> Result<()> {
    bg_key_down(window, key)?;
    std::thread::sleep(jitter_delay(hold_ms, jitter_ms));
    bg_key_up(window, key)
}

/// Send `WM_MOUSEMOVE` to `window` at desktop coordinates `(x, y)`.
pub fn bg_move(window: &WindowInfo, x: i32, y: i32) -> Result<()> {
    let cx = x - window.client_left;
    let cy = y - window.client_top;
    post_msg(window, WM_MOUSEMOVE, 0, pack_coords(cx, cy))
}

fn bg_mouse_button_msgs(button: MouseButton) -> (u32, u32, usize) {
    match button {
        MouseButton::Left => (WM_LBUTTONDOWN, WM_LBUTTONUP, 0x0001usize),
        MouseButton::Right => (WM_RBUTTONDOWN, WM_RBUTTONUP, 0x0002usize),
        MouseButton::Middle => (WM_MBUTTONDOWN, WM_MBUTTONUP, 0x0010usize),
    }
}

/// Send a background mouse button-down event via `PostMessageW`.
///
/// When `pos` is `Some((x, y))` (desktop coordinates), posts `WM_MOUSEMOVE`
/// followed by the button-down message at the corresponding client coordinates.
/// When `pos` is `None`, posts the button-down message with `lparam = 0`.
pub fn bg_mouse_down(
    window: &WindowInfo,
    button: MouseButton,
    pos: Option<(i32, i32)>,
) -> Result<()> {
    let (down_msg, _, wparam) = bg_mouse_button_msgs(button);
    let lp = match pos {
        Some((x, y)) => {
            let lp = pack_coords(x - window.client_left, y - window.client_top);
            post_msg(window, WM_MOUSEMOVE, 0, lp)?;
            lp
        }
        None => 0,
    };
    post_msg(window, down_msg, wparam, lp)
}

/// Send a background mouse button-up event via `PostMessageW`.
///
/// When `pos` is `Some((x, y))` (desktop coordinates), converts to client
/// coordinates for the message `lparam`. When `None`, uses `lparam = 0`.
pub fn bg_mouse_up(
    window: &WindowInfo,
    button: MouseButton,
    pos: Option<(i32, i32)>,
) -> Result<()> {
    let (_, up_msg, _) = bg_mouse_button_msgs(button);
    let lp = match pos {
        Some((x, y)) => pack_coords(x - window.client_left, y - window.client_top),
        None => 0,
    };
    post_msg(window, up_msg, 0, lp)
}

/// Send a background click via `PostMessageW` at desktop coordinates `(x, y)`.
pub fn bg_click(
    window: &WindowInfo,
    button: MouseButton,
    x: i32,
    y: i32,
    hold_ms: u64,
    jitter_ms: u64,
) -> Result<()> {
    bg_mouse_down(window, button, Some((x, y)))?;
    std::thread::sleep(jitter_delay(hold_ms, jitter_ms));
    bg_mouse_up(window, button, Some((x, y)))
}

/// Send `WM_MOUSEWHEEL` to `window` (background mode).
pub fn bg_wheel(window: &WindowInfo, delta: i32) -> Result<()> {
    let wparam = ((delta as i16 as u16) as usize) << 16;
    post_msg(window, WM_MOUSEWHEEL, wparam, 0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_key_covers_common_and_extended_keys() {
        let w = parse_key("w").unwrap();
        assert_eq!((w.vk, w.scancode, w.extended), (0x57, 0x11, false));
        let space = parse_key("Space").unwrap();
        assert_eq!(
            (space.vk, space.scancode, space.extended),
            (0x20, 0x39, false)
        );
        let up = parse_key("UP").unwrap();
        assert!(up.extended);
        assert_eq!(up.scancode, 0x48);
        let f12 = parse_key("f12").unwrap();
        assert_eq!(f12.scancode, 0x58);
        assert!(parse_key("NonExistentKey").is_err());
    }

    #[test]
    fn parse_mouse_button_aliases() {
        assert_eq!(parse_mouse_button("left").unwrap(), MouseButton::Left);
        assert_eq!(parse_mouse_button("RMB").unwrap(), MouseButton::Right);
        assert_eq!(parse_mouse_button("middle").unwrap(), MouseButton::Middle);
        assert!(parse_mouse_button("side").is_err());
    }

    #[test]
    fn normalize_virtual_desktop_maps_bounds() {
        assert_eq!(normalize_virtual_desktop(0, 0, 0, 0, 1920, 1080), (0, 0));
        assert_eq!(
            normalize_virtual_desktop(1919, 1079, 0, 0, 1920, 1080),
            (65535, 65535)
        );
        // Secondary monitor shifted left of primary.
        assert_eq!(
            normalize_virtual_desktop(-1920, 0, -1920, 0, 3840, 1080),
            (0, 0)
        );
    }

    #[test]
    fn key_lparam_sets_scan_extended_and_up_bits() {
        let down = key_lparam(0x11, false, false) as u32;
        assert_eq!(down, 1 | (0x11 << 16));
        let up_ext = key_lparam(0x48, true, true) as u32;
        assert_eq!(up_ext, 1 | (0x48 << 16) | (1 << 24) | (1 << 30) | (1 << 31));
    }
}
