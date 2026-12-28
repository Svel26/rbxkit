//! Memory-driven world-to-screen projection (docs/ARCHITECTURE.md §3.7).
//!
//! Reads `Workspace.CurrentCamera.CFrame` and `FieldOfView` from memory and
//! projects a 3D world point (or DataModel instance) into screen coordinates.
//! Pure safe Rust over [`MemReader`] and [`crate::props`].

use serde::Serialize;

use crate::attach::WindowInfo;
use crate::datamodel;
use crate::error::{Error, Result};
use crate::memory::MemReader;
use crate::offsets::Offsets;
use crate::props::{self, GetResult};

/// Near clip distance matching standard perspective projection.
const NEAR_CLIP: f64 = 0.1;

/// 3D world-space vector.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct Vec3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

/// 2D point (screen or NDC).
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct Vec2 {
    pub x: f64,
    pub y: f64,
}

/// Camera pose and vertical FOV (degrees).
///
/// `rotation` is row-major `[m11, m12, m13, m21, m22, m23, m31, m32, m33]`
/// matching Roblox `CFrame` memory layout where columns 0/1/2 are the
/// Right/Up/Back basis vectors.
#[derive(Debug, Clone, Copy, Serialize)]
pub struct CameraState {
    pub position: Vec3,
    pub rotation: [f64; 9],
    pub fov_deg: f64,
}

/// Screen-space viewport rectangle (the Roblox window client area).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
pub struct Viewport {
    pub left: i32,
    pub top: i32,
    pub width: i32,
    pub height: i32,
}

impl Viewport {
    pub fn from_window(window: &WindowInfo) -> Self {
        Self {
            left: window.client_left,
            top: window.client_top,
            width: window.client_width().max(1),
            height: window.client_height().max(1),
        }
    }
}

/// Result of projecting a 3D world point onto a [`Viewport`].
#[derive(Debug, Clone, Copy, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct Projection {
    pub visible: bool,
    pub in_front: bool,
    pub distance: f64,
    /// Absolute desktop screen coordinates.
    pub screen: Vec2,
    /// Viewport-relative coordinates `(0..width, 0..height)`.
    pub viewport: Vec2,
    pub world: Vec3,
    pub ndc: Vec2,
}

/// Project a world-space point through `camera` onto `viewport`.
pub fn project_point(camera: &CameraState, viewport: &Viewport, world: Vec3) -> Projection {
    let dx = world.x - camera.position.x;
    let dy = world.y - camera.position.y;
    let dz = world.z - camera.position.z;
    let distance = (dx * dx + dy * dy + dz * dz).sqrt();

    let m = &camera.rotation;
    // Transpose(R) * d: dot with Right (col 0), Up (col 1), Back (col 2).
    let cam_x = m[0] * dx + m[3] * dy + m[6] * dz;
    let cam_y = m[1] * dx + m[4] * dy + m[7] * dz;
    let cam_z = m[2] * dx + m[5] * dy + m[8] * dz;

    let in_front = cam_z < -NEAR_CLIP;
    let w = f64::from(viewport.width.max(1));
    let h = f64::from(viewport.height.max(1));
    let aspect = w / h;
    let tan_half = (camera.fov_deg.to_radians() * 0.5).tan().max(1e-6);

    let (ndc_x, ndc_y) = if in_front {
        (
            (cam_x / -cam_z) / (tan_half * aspect),
            (cam_y / -cam_z) / tan_half,
        )
    } else {
        (0.0, 0.0)
    };

    const NDC_EPS: f64 = 1e-9;
    let visible = in_front && ndc_x.abs() <= 1.0 + NDC_EPS && ndc_y.abs() <= 1.0 + NDC_EPS;
    let vp_x = (ndc_x + 1.0) * 0.5 * w;
    let vp_y = (1.0 - ndc_y) * 0.5 * h;
    let screen = Vec2 {
        x: f64::from(viewport.left) + vp_x,
        y: f64::from(viewport.top) + vp_y,
    };

    Projection {
        visible,
        in_front,
        distance,
        screen,
        viewport: Vec2 { x: vp_x, y: vp_y },
        world,
        ndc: Vec2 { x: ndc_x, y: ndc_y },
    }
}

/// Read the active camera's CFrame and vertical FOV (degrees).
pub fn read_camera<R: MemReader>(
    mem: &R,
    offsets: &Offsets,
    data_model: u64,
) -> Result<CameraState> {
    let cf_val = match props::get(
        mem,
        offsets,
        data_model,
        "Workspace",
        "CurrentCamera.CFrame",
    )? {
        GetResult::Supported { value, .. } if !value.is_null() => value,
        _ => {
            return Err(Error::Other(
                "Workspace.CurrentCamera.CFrame unavailable".into(),
            ))
        }
    };
    let fov_val = match props::get(
        mem,
        offsets,
        data_model,
        "Workspace",
        "CurrentCamera.FieldOfView",
    )? {
        GetResult::Supported { value, .. } => value.as_f64().unwrap_or(70.0),
        _ => 70.0,
    };

    let pos = &cf_val["position"];
    let rot = &cf_val["rotation"];
    let num = |v: &serde_json::Value, key: &str| {
        v[key]
            .as_f64()
            .ok_or_else(|| Error::Other(format!("camera CFrame missing '{key}'")))
    };

    Ok(CameraState {
        position: Vec3 {
            x: num(pos, "x")?,
            y: num(pos, "y")?,
            z: num(pos, "z")?,
        },
        rotation: [
            num(rot, "m11")?,
            num(rot, "m12")?,
            num(rot, "m13")?,
            num(rot, "m21")?,
            num(rot, "m22")?,
            num(rot, "m23")?,
            num(rot, "m31")?,
            num(rot, "m32")?,
            num(rot, "m33")?,
        ],
        fov_deg: fov_val,
    })
}

/// Extract a world position from a DataModel path (`BasePart`, `Camera`, or a
/// `Model`/`Character` by falling back to `HumanoidRootPart`, `Head`, or the
/// first child with a readable `Position`).
pub fn read_world_position<R: MemReader>(
    mem: &R,
    offsets: &Offsets,
    data_model: u64,
    path: &str,
) -> Result<Vec3> {
    if let Some(pos) = try_read_position(mem, offsets, data_model, path)? {
        return Ok(pos);
    }

    let addr = datamodel::resolve_path(mem, offsets, data_model, path)?;
    let children = datamodel::read_children(mem, offsets, addr)?;
    let mut named: Vec<(String, u64)> = Vec::with_capacity(children.len());
    for child in children {
        let name = datamodel::read_name(mem, offsets, child).unwrap_or_default();
        named.push((name, child));
    }

    for preferred in ["HumanoidRootPart", "Head"] {
        if let Some((name, child_addr)) = named.iter().find(|(n, _)| n == preferred) {
            let child_path = format!("{path}.{name}");
            if let Some(pos) = try_read_position_at(mem, offsets, &child_path, *child_addr)? {
                return Ok(pos);
            }
        }
    }

    for (name, child_addr) in named.into_iter().take(32) {
        let child_path = format!("{path}.{name}");
        if let Some(pos) = try_read_position_at(mem, offsets, &child_path, child_addr)? {
            return Ok(pos);
        }
    }

    Err(Error::Other(format!(
        "'{path}' has no readable Position property (nor any positioned child)"
    )))
}

/// Project a 2D `GuiBase2D` element (absolute position + size) onto `viewport`.
pub fn project_gui_rect(
    abs_pos: Vec2,
    abs_size: Vec2,
    inset_y: f64,
    gui_visible: bool,
    viewport: &Viewport,
) -> Projection {
    let vp_x = abs_pos.x + abs_size.x * 0.5;
    let vp_y = abs_pos.y + abs_size.y * 0.5 + inset_y;
    let w = f64::from(viewport.width.max(1));
    let h = f64::from(viewport.height.max(1));
    let visible = gui_visible
        && abs_size.x > 0.0
        && abs_size.y > 0.0
        && vp_x >= 0.0
        && vp_x <= w
        && vp_y >= 0.0
        && vp_y <= h;
    let ndc = Vec2 {
        x: (vp_x / w) * 2.0 - 1.0,
        y: 1.0 - (vp_y / h) * 2.0,
    };
    Projection {
        visible,
        in_front: true,
        distance: 0.0,
        screen: Vec2 {
            x: f64::from(viewport.left) + vp_x,
            y: f64::from(viewport.top) + vp_y,
        },
        viewport: Vec2 { x: vp_x, y: vp_y },
        world: Vec3 {
            x: abs_pos.x,
            y: abs_pos.y,
            z: 0.0,
        },
        ndc,
    }
}

/// Read camera + target position (or 2D `GuiBase2D` bounds for `PlayerGui`
/// elements) from memory and project to screen coordinates.
pub fn project_path<R: MemReader>(
    mem: &R,
    offsets: &Offsets,
    data_model: u64,
    path: &str,
    viewport: &Viewport,
) -> Result<Projection> {
    if let (Some(abs_pos), Some(abs_size)) = (
        try_read_vec2(mem, offsets, data_model, path, "AbsolutePosition")?,
        try_read_vec2(mem, offsets, data_model, path, "AbsoluteSize")?,
    ) {
        let gui_visible = match props::get(mem, offsets, data_model, path, "Visible")? {
            GetResult::Supported { value, .. } => value.as_bool().unwrap_or(true),
            GetResult::Unsupported { .. } => true,
        };
        return Ok(project_gui_rect(
            abs_pos,
            abs_size,
            0.0,
            gui_visible,
            viewport,
        ));
    }

    let camera = read_camera(mem, offsets, data_model)?;
    let world = read_world_position(mem, offsets, data_model, path)?;
    Ok(project_point(&camera, viewport, world))
}

fn try_read_vec2<R: MemReader>(
    mem: &R,
    offsets: &Offsets,
    data_model: u64,
    path: &str,
    property: &str,
) -> Result<Option<Vec2>> {
    match props::get(mem, offsets, data_model, path, property)? {
        GetResult::Supported { value, .. } => Ok(parse_vec2(&value)),
        GetResult::Unsupported { .. } => Ok(None),
    }
}

fn parse_vec2(value: &serde_json::Value) -> Option<Vec2> {
    Some(Vec2 {
        x: value["x"].as_f64()?,
        y: value["y"].as_f64()?,
    })
}

fn try_read_position<R: MemReader>(
    mem: &R,
    offsets: &Offsets,
    data_model: u64,
    path: &str,
) -> Result<Option<Vec3>> {
    match props::get(mem, offsets, data_model, path, "Position")? {
        GetResult::Supported { value, .. } => Ok(parse_vec3(&value)),
        GetResult::Unsupported { .. } => Ok(None),
    }
}

fn try_read_position_at<R: MemReader>(
    mem: &R,
    offsets: &Offsets,
    path: &str,
    addr: u64,
) -> Result<Option<Vec3>> {
    match props::read_property(mem, offsets, path, addr, "Position")? {
        GetResult::Supported { value, .. } => Ok(parse_vec3(&value)),
        GetResult::Unsupported { .. } => Ok(None),
    }
}

fn parse_vec3(value: &serde_json::Value) -> Option<Vec3> {
    Some(Vec3 {
        x: value["x"].as_f64()?,
        y: value["y"].as_f64()?,
        z: value["z"].as_f64()?,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn identity_cam(fov_deg: f64) -> CameraState {
        CameraState {
            position: Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            rotation: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            fov_deg,
        }
    }

    #[test]
    fn identity_camera_center_point() {
        let vp = Viewport {
            left: 100,
            top: 50,
            width: 800,
            height: 600,
        };
        let p = project_point(
            &identity_cam(90.0),
            &vp,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: -10.0,
            },
        );
        assert!(p.in_front);
        assert!(p.visible);
        assert!((p.distance - 10.0).abs() < 1e-6);
        assert!((p.viewport.x - 400.0).abs() < 1e-6);
        assert!((p.viewport.y - 300.0).abs() < 1e-6);
        assert!((p.screen.x - 500.0).abs() < 1e-6);
        assert!((p.screen.y - 350.0).abs() < 1e-6);
    }

    #[test]
    fn off_center_and_viewport_origin() {
        let vp = Viewport {
            left: 10,
            top: 20,
            width: 1000,
            height: 1000,
        };
        // With 90 deg FOV and square viewport, (10, 10, -10) maps to top-right corner (NDC 1, 1).
        let p = project_point(
            &identity_cam(90.0),
            &vp,
            Vec3 {
                x: 10.0,
                y: 10.0,
                z: -10.0,
            },
        );
        assert!(p.visible);
        assert!((p.ndc.x - 1.0).abs() < 1e-6);
        assert!((p.ndc.y - 1.0).abs() < 1e-6);
        assert!((p.screen.x - 1010.0).abs() < 1e-6);
        assert!((p.screen.y - 20.0).abs() < 1e-6);
    }

    #[test]
    fn yaw_90_degrees_camera() {
        // Yaw +90 deg around Y (looking toward -X):
        // Right = (0,0,-1), Up = (0,1,0), Back = (1,0,0)
        let cam = CameraState {
            position: Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            rotation: [0.0, 0.0, 1.0, 0.0, 1.0, 0.0, -1.0, 0.0, 0.0],
            fov_deg: 90.0,
        };
        let vp = Viewport {
            left: 0,
            top: 0,
            width: 800,
            height: 600,
        };
        let p = project_point(
            &cam,
            &vp,
            Vec3 {
                x: -10.0,
                y: 0.0,
                z: 0.0,
            },
        );
        assert!(p.in_front);
        assert!(p.visible);
        assert!((p.ndc.x).abs() < 1e-6);
        assert!((p.ndc.y).abs() < 1e-6);
    }

    #[test]
    fn behind_camera_and_offscreen_frustum() {
        let vp = Viewport {
            left: 0,
            top: 0,
            width: 800,
            height: 600,
        };
        let behind = project_point(
            &identity_cam(70.0),
            &vp,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 10.0,
            },
        );
        assert!(!behind.in_front);
        assert!(!behind.visible);

        let offscreen = project_point(
            &identity_cam(70.0),
            &vp,
            Vec3 {
                x: 500.0,
                y: 0.0,
                z: -10.0,
            },
        );
        assert!(offscreen.in_front);
        assert!(!offscreen.visible);
        assert!(offscreen.ndc.x > 1.0);
    }

    #[test]
    fn project_gui_rect_visible_inset_and_hidden() {
        let vp = Viewport {
            left: -1920,
            top: 23,
            width: 1920,
            height: 1009,
        };
        let p = project_gui_rect(
            Vec2 { x: 22.0, y: 487.0 },
            Vec2 { x: 170.0, y: 60.0 },
            0.0,
            true,
            &vp,
        );
        assert!(p.visible);
        assert!(p.in_front);
        assert!((p.viewport.x - 107.0).abs() < 1e-6);
        assert!((p.viewport.y - 517.0).abs() < 1e-6);
        assert!((p.screen.x - (-1813.0)).abs() < 1e-6);
        assert!((p.screen.y - 540.0).abs() < 1e-6);

        let with_inset = project_gui_rect(
            Vec2 { x: 22.0, y: 429.0 },
            Vec2 { x: 170.0, y: 60.0 },
            58.0,
            true,
            &vp,
        );
        assert!((with_inset.viewport.y - 517.0).abs() < 1e-6);

        let hidden = project_gui_rect(
            Vec2 { x: 22.0, y: 487.0 },
            Vec2 { x: 170.0, y: 60.0 },
            0.0,
            false,
            &vp,
        );
        assert!(!hidden.visible);

        let off = project_gui_rect(
            Vec2 {
                x: 2500.0,
                y: 100.0,
            },
            Vec2 { x: 100.0, y: 40.0 },
            0.0,
            true,
            &vp,
        );
        assert!(!off.visible);
    }
}
