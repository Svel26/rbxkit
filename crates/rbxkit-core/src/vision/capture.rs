//! Window/region screen capture: DXGI Desktop Duplication with `BitBlt` fallback.
//!
//! Together with `attach`, `memory`, and `input`, this module is part of the
//! crate's Win32 FFI `unsafe` boundary. Every `unsafe` block carries a
//! `SAFETY` note.

use std::path::Path;

use image::RgbaImage;
use serde::Serialize;
use windows::core::Interface;
use windows::Win32::Foundation::HWND;
use windows::Win32::Graphics::Direct3D::D3D_DRIVER_TYPE_HARDWARE;
use windows::Win32::Graphics::Direct3D11::{
    D3D11CreateDevice, ID3D11Device, ID3D11DeviceContext, ID3D11Resource, ID3D11Texture2D,
    D3D11_CPU_ACCESS_READ, D3D11_MAPPED_SUBRESOURCE, D3D11_MAP_READ, D3D11_SDK_VERSION,
    D3D11_TEXTURE2D_DESC, D3D11_USAGE_STAGING,
};
use windows::Win32::Graphics::Dxgi::Common::DXGI_FORMAT_B8G8R8A8_UNORM;
use windows::Win32::Graphics::Dxgi::{
    IDXGIDevice, IDXGIOutput1, IDXGIOutputDuplication, DXGI_ERROR_ACCESS_LOST,
    DXGI_ERROR_WAIT_TIMEOUT, DXGI_OUTDUPL_FRAME_INFO,
};
use windows::Win32::Graphics::Gdi::{
    BitBlt, CreateCompatibleBitmap, CreateCompatibleDC, DeleteDC, DeleteObject, GetDC, GetDIBits,
    ReleaseDC, SelectObject, BITMAPINFO, BITMAPINFOHEADER, BI_RGB, DIB_RGB_COLORS, HBITMAP, HDC,
    HGDIOBJ, SRCCOPY,
};

use crate::attach::WindowInfo;
use crate::error::{Error, Result};

/// Backend that produced a [`CaptureFrame`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum CaptureBackend {
    Dxgi,
    BitBlt,
}

/// Screen-space rectangle to capture.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CaptureRect {
    pub left: i32,
    pub top: i32,
    pub width: u32,
    pub height: u32,
}

impl CaptureRect {
    pub fn from_window_client(window: &WindowInfo) -> Self {
        Self {
            left: window.client_left,
            top: window.client_top,
            width: window.client_width().max(1) as u32,
            height: window.client_height().max(1) as u32,
        }
    }

    pub fn from_window_outer(window: &WindowInfo) -> Self {
        Self {
            left: window.left,
            top: window.top,
            width: window.width().max(1) as u32,
            height: window.height().max(1) as u32,
        }
    }
}

/// One captured RGBA frame.
#[derive(Debug, Clone)]
pub struct CaptureFrame {
    pub width: u32,
    pub height: u32,
    pub origin_x: i32,
    pub origin_y: i32,
    pub backend: CaptureBackend,
    pub rgba: Vec<u8>,
}

impl CaptureFrame {
    pub fn to_rgba_image(&self) -> Result<RgbaImage> {
        RgbaImage::from_raw(self.width, self.height, self.rgba.clone())
            .ok_or_else(|| Error::Other("capture buffer size does not match dimensions".into()))
    }

    pub fn save_png(&self, path: &Path) -> Result<()> {
        let img = self.to_rgba_image()?;
        img.save(path)
            .map_err(|e| Error::Other(format!("failed to save PNG '{}': {e}", path.display())))
    }
}

/// One-shot convenience capture for `rect`.
pub fn capture_rect(rect: CaptureRect) -> Result<CaptureFrame> {
    let mut capturer = Capturer::new(rect);
    capturer.capture(rect)
}

struct DxgiState {
    device: ID3D11Device,
    context: ID3D11DeviceContext,
    duplication: IDXGIOutputDuplication,
    staging: Option<(ID3D11Texture2D, u32, u32)>,
    output_left: i32,
    output_top: i32,
    output_right: i32,
    output_bottom: i32,
    last_rgba: Option<(u32, u32, Vec<u8>)>,
}

/// Reusable capturer holding DXGI Desktop Duplication state when available,
/// falling back cleanly to `BitBlt` otherwise.
pub struct Capturer {
    dxgi: Option<DxgiState>,
}

impl Capturer {
    pub fn new(rect: CaptureRect) -> Self {
        Self {
            dxgi: init_dxgi(rect).ok(),
        }
    }

    pub fn capture(&mut self, rect: CaptureRect) -> Result<CaptureFrame> {
        if let Some(state) = self.dxgi.as_mut() {
            match capture_dxgi(state, rect) {
                Ok(Some(frame)) => return Ok(frame),
                Ok(None) => {
                    // Timeout with no cached frame yet: fall through to BitBlt once.
                }
                Err(DxgiFailure::AccessLost) => {
                    self.dxgi = None;
                }
                Err(DxgiFailure::Other) => {
                    self.dxgi = None;
                }
            }
        }
        capture_bitblt(rect)
    }
}

enum DxgiFailure {
    AccessLost,
    Other,
}

fn init_dxgi(rect: CaptureRect) -> std::result::Result<DxgiState, ()> {
    let cx = rect.left + (rect.width / 2) as i32;
    let cy = rect.top + (rect.height / 2) as i32;

    // SAFETY: D3D11CreateDevice initializes a standard hardware device and
    // immediate context into owned COM wrappers.
    let mut device: Option<ID3D11Device> = None;
    let mut context: Option<ID3D11DeviceContext> = None;
    unsafe {
        D3D11CreateDevice(
            None,
            D3D_DRIVER_TYPE_HARDWARE,
            None,
            Default::default(),
            None,
            D3D11_SDK_VERSION,
            Some(&mut device),
            None,
            Some(&mut context),
        )
    }
    .map_err(|_| ())?;
    let device = device.ok_or(())?;
    let context = context.ok_or(())?;

    // SAFETY: standard COM QueryInterface / enumeration on owned DXGI objects.
    let dxgi_device: IDXGIDevice = device.cast().map_err(|_| ())?;
    let adapter = unsafe { dxgi_device.GetAdapter() }.map_err(|_| ())?;

    let mut chosen = None;
    let mut idx = 0u32;
    loop {
        let Ok(output) = (unsafe { adapter.EnumOutputs(idx) }) else {
            break;
        };
        let Ok(desc) = (unsafe { output.GetDesc() }) else {
            idx += 1;
            continue;
        };
        let r = desc.DesktopCoordinates;
        if cx >= r.left && cx < r.right && cy >= r.top && cy < r.bottom {
            chosen = Some((output, r));
            break;
        }
        idx += 1;
    }
    let (output, out_rect) = chosen.ok_or(())?;
    let output1: IDXGIOutput1 = output.cast().map_err(|_| ())?;
    let duplication = unsafe { output1.DuplicateOutput(&device) }.map_err(|_| ())?;

    Ok(DxgiState {
        device,
        context,
        duplication,
        staging: None,
        output_left: out_rect.left,
        output_top: out_rect.top,
        output_right: out_rect.right,
        output_bottom: out_rect.bottom,
        last_rgba: None,
    })
}

fn capture_dxgi(
    state: &mut DxgiState,
    rect: CaptureRect,
) -> std::result::Result<Option<CaptureFrame>, DxgiFailure> {
    let cached_or_none =
        |state: &DxgiState| -> std::result::Result<Option<CaptureFrame>, DxgiFailure> {
            if let Some((w, h, rgba)) = &state.last_rgba {
                if *w == rect.width && *h == rect.height {
                    return Ok(Some(CaptureFrame {
                        width: rect.width,
                        height: rect.height,
                        origin_x: rect.left,
                        origin_y: rect.top,
                        backend: CaptureBackend::Dxgi,
                        rgba: rgba.clone(),
                    }));
                }
            }
            Ok(None)
        };

    // On the initial AcquireNextFrame right after DuplicateOutput, DXGI can
    // succeed with LastPresentTime == 0 (blank/cursor-only frame). Retry up to
    // 3 times before returning the cached frame or falling back to BitBlt.
    let mut desktop_resource = None;
    for attempt in 0..3 {
        let mut info = DXGI_OUTDUPL_FRAME_INFO::default();
        let mut resource = None;
        // SAFETY: calls AcquireNextFrame on our owned duplication handle; every
        // successful acquire is paired with ReleaseFrame (either on retry below
        // or before capture_dxgi returns).
        let acquire = unsafe {
            state
                .duplication
                .AcquireNextFrame(50, &mut info, &mut resource)
        };
        if let Err(e) = acquire {
            if e.code() == DXGI_ERROR_WAIT_TIMEOUT {
                return cached_or_none(state);
            }
            if e.code() == DXGI_ERROR_ACCESS_LOST {
                return Err(DxgiFailure::AccessLost);
            }
            return Err(DxgiFailure::Other);
        }
        if info.LastPresentTime == 0 {
            // SAFETY: release the empty/cursor-only frame before retrying.
            let _ = unsafe { state.duplication.ReleaseFrame() };
            if attempt == 2 {
                return cached_or_none(state);
            }
            continue;
        }
        desktop_resource = resource;
        break;
    }
    let Some(resource) = desktop_resource else {
        return cached_or_none(state);
    };

    let result = (|| -> std::result::Result<CaptureFrame, DxgiFailure> {
        let tex: ID3D11Texture2D = resource.cast().map_err(|_| DxgiFailure::Other)?;
        let mut desc = D3D11_TEXTURE2D_DESC::default();
        // SAFETY: queries metadata of the acquired DXGI texture.
        unsafe { tex.GetDesc(&mut desc) };
        if desc.Format != DXGI_FORMAT_B8G8R8A8_UNORM {
            return Err(DxgiFailure::Other);
        }

        let need_new_staging = match &state.staging {
            Some((_, sw, sh)) => *sw != desc.Width || *sh != desc.Height,
            None => true,
        };
        if need_new_staging {
            let staging_desc = D3D11_TEXTURE2D_DESC {
                Width: desc.Width,
                Height: desc.Height,
                MipLevels: 1,
                ArraySize: 1,
                Format: DXGI_FORMAT_B8G8R8A8_UNORM,
                SampleDesc: desc.SampleDesc,
                Usage: D3D11_USAGE_STAGING,
                BindFlags: 0,
                CPUAccessFlags: D3D11_CPU_ACCESS_READ.0 as u32,
                MiscFlags: 0,
            };
            let mut staging_tex: Option<ID3D11Texture2D> = None;
            // SAFETY: allocates a CPU-readable staging texture on our owned device.
            unsafe {
                state
                    .device
                    .CreateTexture2D(&staging_desc, None, Some(&mut staging_tex))
            }
            .map_err(|_| DxgiFailure::Other)?;
            let staging_tex = staging_tex.ok_or(DxgiFailure::Other)?;
            state.staging = Some((staging_tex, desc.Width, desc.Height));
        }

        let (staging_tex, _, _) = state.staging.as_ref().ok_or(DxgiFailure::Other)?;
        let src_res: ID3D11Resource = tex.cast().map_err(|_| DxgiFailure::Other)?;
        let dst_res: ID3D11Resource = staging_tex.cast().map_err(|_| DxgiFailure::Other)?;

        // SAFETY: copies desktop texture into our matching staging texture and
        // maps it for CPU read, unmapping before ReleaseFrame.
        unsafe { state.context.CopyResource(&dst_res, &src_res) };
        let mut mapped = D3D11_MAPPED_SUBRESOURCE::default();
        unsafe {
            state
                .context
                .Map(&dst_res, 0, D3D11_MAP_READ, 0, Some(&mut mapped))
        }
        .map_err(|_| DxgiFailure::Other)?;

        let out_w = (state.output_right - state.output_left).max(1) as u32;
        let out_h = (state.output_bottom - state.output_top).max(1) as u32;
        let pitch = mapped.RowPitch as usize;
        let rect_w = rect.width as usize;
        let rect_h = rect.height as usize;
        let total_rows = out_h.min(desc.Height) as usize;
        let total_cols = out_w.min(desc.Width) as usize;

        let dst_x0 = (state.output_left - rect.left).max(0) as usize;
        let src_x0 = (rect.left - state.output_left).max(0) as usize;
        let copy_cols = rect_w
            .saturating_sub(dst_x0)
            .min(total_cols.saturating_sub(src_x0));

        let dst_y0 = (state.output_top - rect.top).max(0) as usize;
        let src_y0 = (rect.top - state.output_top).max(0) as usize;
        let copy_rows = rect_h
            .saturating_sub(dst_y0)
            .min(total_rows.saturating_sub(src_y0));

        let mut rgba = vec![0u8; rect_w * rect_h * 4];
        let fully_contained = copy_cols == rect_w && copy_rows == rect_h;
        if !fully_contained {
            for px in rgba.as_chunks_mut::<4>().0 {
                px[3] = 255;
            }
        }

        // SAFETY: `mapped.pData` stays valid until `Unmap`; row and column
        // spans are clamped to `total_rows` and `total_cols`.
        let src_ptr = mapped.pData as *const u8;
        if copy_cols > 0 {
            for row in 0..copy_rows {
                let sy = src_y0 + row;
                let dy = dst_y0 + row;
                let src_row = unsafe {
                    let row_ptr = src_ptr.add(sy * pitch + src_x0 * 4);
                    std::slice::from_raw_parts(row_ptr, copy_cols * 4)
                };
                let dst_start = (dy * rect_w + dst_x0) * 4;
                let dst_row = &mut rgba[dst_start..dst_start + copy_cols * 4];
                for (s, d) in src_row
                    .as_chunks::<4>()
                    .0
                    .iter()
                    .zip(dst_row.as_chunks_mut::<4>().0.iter_mut())
                {
                    *d = [s[2], s[1], s[0], 255];
                }
            }
        }

        unsafe { state.context.Unmap(&dst_res, 0) };
        state.last_rgba = Some((rect.width, rect.height, rgba.clone()));
        Ok(CaptureFrame {
            width: rect.width,
            height: rect.height,
            origin_x: rect.left,
            origin_y: rect.top,
            backend: CaptureBackend::Dxgi,
            rgba,
        })
    })();

    // SAFETY: always release the frame acquired above.
    let _ = unsafe { state.duplication.ReleaseFrame() };
    result.map(Some)
}

struct ScreenDc(HDC);
impl Drop for ScreenDc {
    fn drop(&mut self) {
        // SAFETY: releases the desktop DC returned by GetDC(null).
        let _ = unsafe { ReleaseDC(HWND(std::ptr::null_mut()), self.0) };
    }
}

struct MemDc(HDC);
impl Drop for MemDc {
    fn drop(&mut self) {
        // SAFETY: deletes the memory DC created by CreateCompatibleDC.
        let _ = unsafe { DeleteDC(self.0) };
    }
}

struct OwnedBitmap(HBITMAP);
impl Drop for OwnedBitmap {
    fn drop(&mut self) {
        // SAFETY: deletes the bitmap created by CreateCompatibleBitmap.
        let _ = unsafe { DeleteObject(HGDIOBJ(self.0 .0)) };
    }
}

struct SelectGuard {
    dc: HDC,
    prev: HGDIOBJ,
}
impl Drop for SelectGuard {
    fn drop(&mut self) {
        // SAFETY: restores the previously selected GDI object before deletion.
        let _ = unsafe { SelectObject(self.dc, self.prev) };
    }
}

fn capture_bitblt(rect: CaptureRect) -> Result<CaptureFrame> {
    if rect.width == 0 || rect.height == 0 {
        return Err(Error::BadArguments {
            message: "capture rect has zero area".to_string(),
        });
    }
    let w = rect.width as i32;
    let h = rect.height as i32;

    // SAFETY: standard GDI BitBlt capture sequence; every handle is owned and
    // released/deleted via RAII guards in reverse creation order.
    let screen_raw = unsafe { GetDC(HWND(std::ptr::null_mut())) };
    if screen_raw.0.is_null() {
        return Err(Error::Win32 {
            message: "GetDC(null) returned null".to_string(),
        });
    }
    let screen_dc = ScreenDc(screen_raw);

    let mem_raw = unsafe { CreateCompatibleDC(screen_dc.0) };
    if mem_raw.0.is_null() {
        return Err(Error::Win32 {
            message: "CreateCompatibleDC returned null".to_string(),
        });
    }
    let mem_dc = MemDc(mem_raw);

    let bmp_raw = unsafe { CreateCompatibleBitmap(screen_dc.0, w, h) };
    if bmp_raw.0.is_null() {
        return Err(Error::Win32 {
            message: "CreateCompatibleBitmap returned null".to_string(),
        });
    }
    let bmp = OwnedBitmap(bmp_raw);

    let prev = unsafe { SelectObject(mem_dc.0, HGDIOBJ(bmp.0 .0)) };
    let _select_guard = SelectGuard { dc: mem_dc.0, prev };

    unsafe {
        BitBlt(
            mem_dc.0,
            0,
            0,
            w,
            h,
            screen_dc.0,
            rect.left,
            rect.top,
            SRCCOPY,
        )
    }
    .map_err(|e| Error::Win32 {
        message: format!("BitBlt: {e}"),
    })?;

    let mut bmi = BITMAPINFO {
        bmiHeader: BITMAPINFOHEADER {
            biSize: std::mem::size_of::<BITMAPINFOHEADER>() as u32,
            biWidth: w,
            biHeight: -h, // top-down DIB
            biPlanes: 1,
            biBitCount: 32,
            biCompression: BI_RGB.0,
            ..Default::default()
        },
        ..Default::default()
    };

    let mut buf = vec![0u8; (rect.width * rect.height * 4) as usize];
    let lines = unsafe {
        GetDIBits(
            mem_dc.0,
            bmp.0,
            0,
            rect.height,
            Some(buf.as_mut_ptr() as *mut std::ffi::c_void),
            &mut bmi,
            DIB_RGB_COLORS,
        )
    };
    if lines == 0 {
        return Err(Error::Win32 {
            message: "GetDIBits returned 0 lines".to_string(),
        });
    }

    // BGRA -> RGBA in place.
    for px in buf.as_chunks_mut::<4>().0 {
        px.swap(0, 2);
        px[3] = 255;
    }

    Ok(CaptureFrame {
        width: rect.width,
        height: rect.height,
        origin_x: rect.left,
        origin_y: rect.top,
        backend: CaptureBackend::BitBlt,
        rgba: buf,
    })
}
