//! Fast batch snapshot of `BasePart` geometry in the DataModel.
//!
//! Used by external navigation/pathfinding (`python/nav.py`) to capture
//! obstacles in a single session call instead of issuing thousands of
//! individual `get` requests. Pure safe Rust over [`MemReader`] — all field
//! offsets come from [`Offsets`]; nothing is hardcoded.

use std::collections::{HashMap, HashSet};
use std::time::Instant;

use serde::Serialize;

use crate::datamodel;
use crate::error::{Error, Result};
use crate::memory::MemReader;
use crate::offsets::{Offsets, PropertyOffset};
use crate::project::Vec3;
use crate::props;

/// Pointers below this are null-ish (matches `props.rs`).
const MIN_VALID_PTR: u64 = 0x1000;
/// Default cap on returned parts per snapshot.
pub const DEFAULT_MAX_PARTS: usize = 2000;
/// Default cap on returned terrain voxels per snapshot.
pub const DEFAULT_MAX_VOXELS: usize = 20_000;
/// Safety cap on total instance nodes visited during one snapshot.
const MAX_VISITED_NODES: usize = 100_000;
/// Maximum number of collision groups in Roblox's 32-bit mask table.
const MAX_COLLISION_GROUPS: usize = 32;
/// Stride between SSO strings inside `CollisionGroupTable`.
const COLLISION_GROUP_NAME_STRIDE: u64 = 0x20;
/// Maximum convex hull children accepted on one `TriangleMeshPart`.
const MAX_HULL_CHILDREN: usize = 256;
/// Terrain voxel edge length in studs.
const VOXEL_SIZE: f64 = 4.0;
/// Voxels per side of a `SmoothGrid` MIP-0 chunk.
const CHUNK_DIM: i32 = 32;
/// Safety cap on `SmoothGrid` chunks walked in a single query.
const MAX_TERRAIN_CHUNKS: usize = 4096;
/// Maximum allocated 128-byte strips per chunk.
const MAX_SUB_STRIPS: u32 = 1024;

/// A single entry in `World.CollisionGroupTable`.
#[derive(Debug, Clone, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct CollisionGroupInfo {
    pub id: u8,
    pub name: String,
    pub mask: u32,
}

/// Decoded 32×32 collision group matrix from `World.CollisionGroupTable`.
#[derive(Debug, Clone, Default, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct CollisionGroupTable {
    pub groups: Vec<CollisionGroupInfo>,
}

impl CollisionGroupTable {
    /// Returns `true` if group `a` collides with group `b`.
    /// Unknown groups default to collidable (`true`).
    pub fn collides(&self, a: u8, b: u8) -> bool {
        match self.groups.iter().find(|g| g.id == a) {
            Some(info) => (info.mask & (1u32 << (b & 31))) != 0,
            None => true,
        }
    }

    /// Look up the name of collision group `id`.
    pub fn name_of(&self, id: u8) -> Option<&str> {
        self.groups
            .iter()
            .find(|g| g.id == id)
            .map(|g| g.name.as_str())
    }
}

/// Local-space axis-aligned bounding box of a convex hull child.
#[derive(Debug, Clone, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct LocalBox {
    pub min: Vec3,
    pub max: Vec3,
}

/// Compact world-space snapshot of a single `BasePart` (or subclass).
#[derive(Debug, Clone, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct PartSnapshot {
    pub path: String,
    pub class: String,
    pub position: Vec3,
    /// Row-major 3×3 rotation matrix `[m11, m12, m13, m21, m22, m23, m31, m32, m33]`.
    pub rotation: [f64; 9],
    pub size: Vec3,
    pub transparency: f64,
    pub anchored: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub can_collide: Option<bool>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub collision_group_id: Option<u8>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub collision_group: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub collision_fidelity: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub collision_hulls: Option<Vec<LocalBox>>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub velocity: Option<Vec3>,
}

const MOTION_MIN_DT_S: f64 = 0.015;
const MOTION_MAX_DT_S: f64 = 2.5;
const MOTION_MIN_MOVE_SPEED: f64 = 0.25;
const MOTION_MAX_VALID_SPEED: f64 = 500.0;
const MOTION_STALE_TTL_S: f64 = 10.0;

/// Tracks part positions across snapshots to estimate linear velocity.
/// Works for both physics-driven parts and anchored CFrame-tweened platforms.
#[derive(Debug, Default)]
pub struct MotionTracker {
    prev: HashMap<String, (Vec3, Instant)>,
}

impl MotionTracker {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn is_empty(&self) -> bool {
        self.prev.is_empty()
    }

    pub fn update(&mut self, parts: &mut [PartSnapshot], now: Instant) {
        for part in parts.iter_mut() {
            if let Some(&(old_pos, old_t)) = self.prev.get(&part.path) {
                let dt = now.duration_since(old_t).as_secs_f64();
                if (MOTION_MIN_DT_S..=MOTION_MAX_DT_S).contains(&dt) {
                    let vx = (part.position.x - old_pos.x) / dt;
                    let vy = (part.position.y - old_pos.y) / dt;
                    let vz = (part.position.z - old_pos.z) / dt;
                    let speed = (vx * vx + vy * vy + vz * vz).sqrt();
                    if (MOTION_MIN_MOVE_SPEED..=MOTION_MAX_VALID_SPEED).contains(&speed) {
                        part.velocity = Some(Vec3 {
                            x: vx,
                            y: vy,
                            z: vz,
                        });
                    } else if speed < MOTION_MIN_MOVE_SPEED {
                        part.velocity = Some(Vec3 {
                            x: 0.0,
                            y: 0.0,
                            z: 0.0,
                        });
                    }
                }
            }
            self.prev.insert(part.path.clone(), (part.position, now));
        }
        self.prev
            .retain(|_, (_, t)| now.duration_since(*t).as_secs_f64() <= MOTION_STALE_TTL_S);
    }
}

/// Returns the magnitude of a part's estimated velocity, or `0.0` if unknown.
pub fn part_speed(part: &PartSnapshot) -> f64 {
    match part.velocity {
        Some(v) => (v.x * v.x + v.y * v.y + v.z * v.z).sqrt(),
        None => 0.0,
    }
}

/// A single decoded `SmoothGrid` MIP-0 terrain voxel.
#[derive(Debug, Clone, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct TerrainVoxel {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub material_id: u8,
    pub material: String,
    pub occupancy: f32,
    pub water_occupancy: f32,
}

/// Filter options for [`collect_terrain_voxels`].
#[derive(Debug, Clone)]
pub struct TerrainQuery {
    pub center: Option<Vec3>,
    pub radius: Option<f64>,
    pub min_occupancy: f32,
    pub max_voxels: usize,
}

impl Default for TerrainQuery {
    fn default() -> Self {
        Self {
            center: None,
            radius: None,
            min_occupancy: 0.05,
            max_voxels: DEFAULT_MAX_VOXELS,
        }
    }
}

/// Filter options for [`collect_parts`].
#[derive(Debug, Clone)]
pub struct PartsQuery {
    /// Root instance path to walk (defaults to `"Workspace"`).
    pub root_path: Option<String>,
    /// Optional sphere center for radius filtering.
    pub center: Option<Vec3>,
    /// Optional sphere radius (in studs). Expanded by each part's bounding
    /// sphere radius so huge floors like `Baseplate` stay included.
    pub radius: Option<f64>,
    /// Maximum number of parts to return.
    pub max_parts: usize,
    /// Instance path prefixes whose entire subtrees are pruned.
    pub exclude_prefixes: Vec<String>,
    /// Skip parts explicitly marked `can_collide == Some(false)`.
    pub only_collidable: bool,
    /// When `only_collidable` is set, skip parts that do not collide with this group ID.
    pub collider_group: Option<u8>,
    /// Decode convex hull boxes for non-Box `TriangleMeshPart` geometry.
    pub include_hulls: bool,
}

impl Default for PartsQuery {
    fn default() -> Self {
        Self {
            root_path: None,
            center: None,
            radius: None,
            max_parts: DEFAULT_MAX_PARTS,
            exclude_prefixes: Vec::new(),
            only_collidable: false,
            collider_group: None,
            include_hulls: true,
        }
    }
}

/// Pre-resolved `MeshGeometry` offsets for convex hull decomposition.
struct MeshGeomOffsets {
    size: u64,
    mesh_data: u64,
    scale: u64,
    compound: u64,
    children_begin: u64,
    children_end: u64,
    child_stride: u64,
    child_margin: u64,
    child_aabb_min: u64,
    child_aabb_max: u64,
}

impl MeshGeomOffsets {
    fn from_offsets(offsets: &Offsets) -> Option<Self> {
        let get = |name: &str| match offsets.property("MeshGeometry", name) {
            Some(PropertyOffset::Direct(o)) => Some(*o),
            _ => None,
        };
        let child_stride = get("ChildStride")?;
        if child_stride == 0 {
            return None;
        }
        Some(Self {
            size: get("Size")?,
            mesh_data: get("MeshData")?,
            scale: get("Scale")?,
            compound: get("Compound")?,
            children_begin: get("ChildrenBegin")?,
            children_end: get("ChildrenEnd")?,
            child_stride,
            child_margin: get("ChildMargin")?,
            child_aabb_min: get("ChildAabbMin")?,
            child_aabb_max: get("ChildAabbMax")?,
        })
    }
}

/// Pre-resolved `BasePart` offsets for fast inner-loop reads.
struct PartOffsets {
    primitive: Option<u64>,
    cframe: Option<PropertyOffset>,
    size: Option<PropertyOffset>,
    transparency: Option<u64>,
    anchored: Option<PropertyOffset>,
    can_collide: Option<PropertyOffset>,
    collision_group_id: Option<PropertyOffset>,
    geometry: Option<PropertyOffset>,
    collision_fidelity: Option<u64>,
    mesh_geom: Option<MeshGeomOffsets>,
}

impl PartOffsets {
    fn from_offsets(offsets: &Offsets) -> Self {
        let direct = |class: &str, name: &str| match offsets.property(class, name) {
            Some(PropertyOffset::Direct(o)) => Some(*o),
            _ => None,
        };
        let cloned = |name: &str| offsets.property("BasePart", name).cloned();
        Self {
            primitive: direct("BasePart", "Primitive"),
            cframe: cloned("CFrame"),
            size: cloned("Size"),
            transparency: direct("BasePart", "Transparency"),
            anchored: cloned("Anchored"),
            can_collide: cloned("CanCollide"),
            collision_group_id: cloned("CollisionGroupId"),
            geometry: cloned("Geometry"),
            collision_fidelity: direct("TriangleMeshPart", "CollisionFidelity"),
            mesh_geom: MeshGeomOffsets::from_offsets(offsets),
        }
    }
}

fn is_excluded(path: &str, prefixes: &[String]) -> bool {
    prefixes.iter().any(|p| {
        let p = p.trim_end_matches('.');
        !p.is_empty()
            && (path == p
                || (path.len() > p.len()
                    && path.starts_with(p)
                    && path.as_bytes()[p.len()] == b'.'))
    })
}

fn resolve_part_field_addr(instance: u64, prim: u64, prop: Option<&PropertyOffset>) -> Option<u64> {
    match prop? {
        PropertyOffset::Direct(off) => Some(instance + off),
        PropertyOffset::Via { offset, via } if via == "Primitive" && prim >= MIN_VALID_PTR => {
            Some(prim + offset)
        }
        _ => None,
    }
}

fn f32_at_le(buf: &[u8], off: usize) -> f32 {
    f32::from_le_bytes(buf[off..off + 4].try_into().expect("4-byte slice"))
}

fn read_bytes_array<const N: usize, R: MemReader>(mem: &R, addr: u64) -> Option<[u8; N]> {
    let mut buf = [0u8; N];
    mem.read_bytes(addr, &mut buf).ok()?;
    Some(buf)
}

fn direct_offset(offsets: &Offsets, class: &str, name: &str) -> Option<u64> {
    match offsets.property(class, name) {
        Some(PropertyOffset::Direct(o)) => Some(*o),
        _ => None,
    }
}

/// Read the 32-entry collision group matrix from `Workspace.World.CollisionGroupTable`.
pub fn read_collision_groups<R: MemReader>(
    mem: &R,
    offsets: &Offsets,
    data_model: u64,
) -> Result<CollisionGroupTable> {
    let ws = datamodel::resolve_path(mem, offsets, data_model, "Workspace")?;
    let world_off = direct_offset(offsets, "Workspace", "World").ok_or_else(|| {
        Error::Other("missing Workspace.World offset for CollisionGroupTable".into())
    })?;
    let cgt_off = match offsets.property("Workspace", "CollisionGroupTable") {
        Some(PropertyOffset::Via { offset, via }) if via == "World" => *offset,
        _ => {
            return Err(Error::Other(
                "missing Workspace.CollisionGroupTable offset".into(),
            ));
        }
    };
    let names_off = direct_offset(offsets, "CollisionGroupTable", "Names").unwrap_or(0);
    let masks_off = direct_offset(offsets, "CollisionGroupTable", "Masks")
        .ok_or_else(|| Error::Other("missing CollisionGroupTable.Masks offset".into()))?;

    let world = mem.read_u64(ws + world_off)?;
    if world < MIN_VALID_PTR {
        return Ok(CollisionGroupTable::default());
    }
    let table_addr = mem.read_u64(world + cgt_off)?;
    if table_addr < MIN_VALID_PTR {
        return Ok(CollisionGroupTable::default());
    }

    let mut groups = Vec::new();
    for id in 0..MAX_COLLISION_GROUPS {
        let name_addr = table_addr + names_off + id as u64 * COLLISION_GROUP_NAME_STRIDE;
        let Ok(name) = mem.read_string(name_addr) else {
            continue;
        };
        if name.is_empty() {
            continue;
        }
        let mask_addr = table_addr + masks_off + id as u64 * 4;
        let Some(mask_bytes) = read_bytes_array::<4, _>(mem, mask_addr) else {
            continue;
        };
        let mask = u32::from_le_bytes(mask_bytes);
        groups.push(CollisionGroupInfo {
            id: id as u8,
            name,
            mask,
        });
    }
    Ok(CollisionGroupTable { groups })
}

fn read_collision_hulls<R: MemReader>(
    mem: &R,
    po: &PartOffsets,
    prim: u64,
    part_size: Vec3,
) -> Option<Vec<LocalBox>> {
    let mg = po.mesh_geom.as_ref()?;
    let geom_slot = resolve_part_field_addr(0, prim, po.geometry.as_ref())?;
    let geom = mem.read_u64(geom_slot).ok()?;
    if geom < MIN_VALID_PTR {
        return None;
    }

    // Verify geometry size matches part size within 0.25 studs to avoid BoxGeometry / garbage.
    let gsz_buf = read_bytes_array::<12, _>(mem, geom + mg.size)?;
    let gx = f64::from(f32_at_le(&gsz_buf, 0));
    let gy = f64::from(f32_at_le(&gsz_buf, 4));
    let gz = f64::from(f32_at_le(&gsz_buf, 8));
    if !gx.is_finite()
        || !gy.is_finite()
        || !gz.is_finite()
        || (gx - part_size.x).abs() > 0.25
        || (gy - part_size.y).abs() > 0.25
        || (gz - part_size.z).abs() > 0.25
    {
        return None;
    }

    let mesh_data = mem.read_u64(geom + mg.mesh_data).ok()?;
    if mesh_data < MIN_VALID_PTR {
        return None;
    }
    let sc_buf = read_bytes_array::<12, _>(mem, geom + mg.scale)?;
    let sx = f64::from(f32_at_le(&sc_buf, 0));
    let sy = f64::from(f32_at_le(&sc_buf, 4));
    let sz = f64::from(f32_at_le(&sc_buf, 8));
    if !sx.is_finite()
        || !sy.is_finite()
        || !sz.is_finite()
        || !(1e-4..1e4).contains(&sx)
        || !(1e-4..1e4).contains(&sy)
        || !(1e-4..1e4).contains(&sz)
    {
        return None;
    }

    let compound = mem.read_u64(mesh_data + mg.compound).ok()?;
    if compound < MIN_VALID_PTR {
        return None;
    }
    let beg = mem.read_u64(compound + mg.children_begin).ok()?;
    let end = mem.read_u64(compound + mg.children_end).ok()?;
    let stride = mg.child_stride as usize;
    if beg < MIN_VALID_PTR || end <= beg {
        return None;
    }
    let byte_len = (end - beg) as usize;
    if !byte_len.is_multiple_of(stride) {
        return None;
    }
    let count = byte_len / stride;
    if count == 0 || count > MAX_HULL_CHILDREN {
        return None;
    }
    let min_off = mg.child_aabb_min as usize;
    let max_off = mg.child_aabb_max as usize;
    let margin_off = mg.child_margin as usize;
    if min_off + 12 > stride || max_off + 12 > stride || margin_off + 4 > stride {
        return None;
    }

    let mut raw = vec![0u8; byte_len];
    mem.read_bytes(beg, &mut raw).ok()?;

    let mut hulls = Vec::with_capacity(count);
    for i in 0..count {
        let ch = &raw[i * stride..(i + 1) * stride];
        let margin = f64::from(f32_at_le(ch, margin_off));
        let margin = if margin.is_finite() && (0.0..1.0).contains(&margin) {
            margin
        } else {
            0.0
        };
        let min_rx = f64::from(f32_at_le(ch, min_off));
        let min_ry = f64::from(f32_at_le(ch, min_off + 4));
        let min_rz = f64::from(f32_at_le(ch, min_off + 8));
        let max_rx = f64::from(f32_at_le(ch, max_off));
        let max_ry = f64::from(f32_at_le(ch, max_off + 4));
        let max_rz = f64::from(f32_at_le(ch, max_off + 8));
        if ![min_rx, min_ry, min_rz, max_rx, max_ry, max_rz]
            .iter()
            .all(|v| v.is_finite())
        {
            continue;
        }
        let (ax, bx) = if min_rx + margin < max_rx - margin {
            ((min_rx + margin) * sx, (max_rx - margin) * sx)
        } else {
            (min_rx * sx, max_rx * sx)
        };
        let (ay, by) = if min_ry + margin < max_ry - margin {
            ((min_ry + margin) * sy, (max_ry - margin) * sy)
        } else {
            (min_ry * sy, max_ry * sy)
        };
        let (az, bz) = if min_rz + margin < max_rz - margin {
            ((min_rz + margin) * sz, (max_rz - margin) * sz)
        } else {
            (min_rz * sz, max_rz * sz)
        };
        if bx <= ax || by <= ay || bz <= az {
            continue;
        }
        hulls.push(LocalBox {
            min: Vec3 {
                x: ax,
                y: ay,
                z: az,
            },
            max: Vec3 {
                x: bx,
                y: by,
                z: bz,
            },
        });
    }
    if hulls.is_empty() {
        None
    } else {
        Some(hulls)
    }
}

fn fidelity_name(val: u8) -> Option<&'static str> {
    props::COLLISION_FIDELITY_NAMES
        .iter()
        .find(|(v, _)| *v == u64::from(val))
        .map(|(_, name)| *name)
}

fn read_part_snapshot<R: MemReader>(
    mem: &R,
    po: &PartOffsets,
    cg_table: Option<&CollisionGroupTable>,
    addr: u64,
    path: String,
    class: String,
    query: &PartsQuery,
) -> Option<PartSnapshot> {
    let prim_off = po.primitive?;
    let prim = mem.read_u64(addr + prim_off).ok()?;
    if prim < MIN_VALID_PTR {
        return None;
    }

    // Read CanCollide early when filtering to avoid unnecessary reads.
    let can_collide = resolve_part_field_addr(addr, prim, po.can_collide.as_ref())
        .and_then(|a| read_bytes_array::<1, _>(mem, a))
        .map(|b| (b[0] & 0x02) != 0);
    if query.only_collidable && can_collide == Some(false) {
        return None;
    }

    let collision_group_id = resolve_part_field_addr(addr, prim, po.collision_group_id.as_ref())
        .and_then(|a| read_bytes_array::<1, _>(mem, a))
        .map(|b| b[0]);
    if query.only_collidable {
        if let (Some(cg), Some(tbl)) = (query.collider_group, cg_table) {
            if !tbl.collides(cg, collision_group_id.unwrap_or(0)) {
                return None;
            }
        }
    }
    let collision_group = collision_group_id.and_then(|id| {
        cg_table
            .and_then(|t| t.name_of(id).map(str::to_string))
            .or_else(|| (id == 0).then(|| "Default".to_string()))
    });

    // CFrame = 36B rotation + 12B position (single syscall).
    let cf_addr = resolve_part_field_addr(addr, prim, po.cframe.as_ref())?;
    let cf_buf = read_bytes_array::<48, _>(mem, cf_addr)?;
    let rotation: [f64; 9] = std::array::from_fn(|i| f64::from(f32_at_le(&cf_buf, i * 4)));
    let position = Vec3 {
        x: f64::from(f32_at_le(&cf_buf, 36)),
        y: f64::from(f32_at_le(&cf_buf, 40)),
        z: f64::from(f32_at_le(&cf_buf, 44)),
    };

    // Size = 3×f32.
    let sz_addr = resolve_part_field_addr(addr, prim, po.size.as_ref())?;
    let sz_buf = read_bytes_array::<12, _>(mem, sz_addr)?;
    let size = Vec3 {
        x: f64::from(f32_at_le(&sz_buf, 0)),
        y: f64::from(f32_at_le(&sz_buf, 4)),
        z: f64::from(f32_at_le(&sz_buf, 8)),
    };

    // Skip obviously invalid/NaN geometry.
    if !position.x.is_finite()
        || !position.y.is_finite()
        || !position.z.is_finite()
        || !size.x.is_finite()
        || !size.y.is_finite()
        || !size.z.is_finite()
    {
        return None;
    }

    // Radius check expanded by part bounding-sphere radius so large floors stay in.
    if let (Some(center), Some(radius)) = (query.center, query.radius) {
        let dx = position.x - center.x;
        let dy = position.y - center.y;
        let dz = position.z - center.z;
        let dist = (dx * dx + dy * dy + dz * dz).sqrt();
        let half_diag = 0.5 * (size.x * size.x + size.y * size.y + size.z * size.z).sqrt();
        if dist > radius + half_diag {
            return None;
        }
    }

    let transparency = po
        .transparency
        .and_then(|off| read_bytes_array::<4, _>(mem, addr + off))
        .map(|b| f64::from(f32::from_le_bytes(b)))
        .unwrap_or(0.0);

    let anchored = resolve_part_field_addr(addr, prim, po.anchored.as_ref())
        .and_then(|a| mem.read_u64(a).ok())
        .map(|v| (v & 0x20) == 0)
        .unwrap_or(false);

    let (collision_fidelity, collision_hulls) = if props::is_triangle_mesh_part_class(&class) {
        let fid_raw = po
            .collision_fidelity
            .and_then(|off| read_bytes_array::<1, _>(mem, addr + off))
            .map(|b| b[0]);
        let fid_name = fid_raw.and_then(fidelity_name).map(str::to_string);
        let hulls = if query.include_hulls && fid_raw != Some(2) {
            read_collision_hulls(mem, po, prim, size)
        } else {
            None
        };
        (fid_name, hulls)
    } else {
        (None, None)
    };

    Some(PartSnapshot {
        path,
        class,
        position,
        rotation,
        size,
        transparency,
        anchored,
        can_collide,
        collision_group_id,
        collision_group,
        collision_fidelity,
        collision_hulls,
        velocity: None,
    })
}

/// Collect a batch snapshot of `BasePart` descendants under `query.root_path`
/// (defaults to `"Workspace"`).
pub fn collect_parts<R: MemReader>(
    mem: &R,
    offsets: &Offsets,
    data_model: u64,
    query: &PartsQuery,
) -> Result<Vec<PartSnapshot>> {
    let root_path = query
        .root_path
        .as_deref()
        .filter(|s| !s.is_empty())
        .unwrap_or("Workspace");
    let root_addr = datamodel::resolve_path(mem, offsets, data_model, root_path)?;
    let po = PartOffsets::from_offsets(offsets);
    let cg_table = read_collision_groups(mem, offsets, data_model).ok();

    let mut out = Vec::new();
    let mut visited = HashSet::new();
    let mut stack: Vec<(u64, String)> = vec![(root_addr, root_path.to_string())];
    let mut visited_count = 0usize;

    while let Some((addr, path)) = stack.pop() {
        if out.len() >= query.max_parts || visited_count >= MAX_VISITED_NODES {
            break;
        }
        if !visited.insert(addr) {
            continue;
        }
        visited_count += 1;

        if is_excluded(&path, &query.exclude_prefixes) {
            continue;
        }

        let class = datamodel::read_class(mem, offsets, addr).unwrap_or_default();
        if props::is_base_part_class(&class) {
            if let Some(snap) = read_part_snapshot(
                mem,
                &po,
                cg_table.as_ref(),
                addr,
                path.clone(),
                class,
                query,
            ) {
                out.push(snap);
                if out.len() >= query.max_parts {
                    break;
                }
            }
        }

        if let Ok(children) = datamodel::read_children(mem, offsets, addr) {
            // Push in reverse so traversal visits children in slot order.
            for child in children.into_iter().rev() {
                if let Ok(name) = datamodel::read_name(mem, offsets, child) {
                    let child_path = if path.is_empty() {
                        name
                    } else {
                        format!("{path}.{name}")
                    };
                    if !is_excluded(&child_path, &query.exclude_prefixes) {
                        stack.push((child, child_path));
                    }
                }
            }
        }
    }

    Ok(out)
}

/// Roblox smooth terrain material IDs.
fn terrain_material_name(id: u8) -> String {
    let s = match id {
        0 => "Air",
        1 => "Water",
        2 => "Grass",
        3 => "Slate",
        4 => "Concrete",
        5 => "Brick",
        6 => "Sand",
        7 => "WoodPlanks",
        8 => "Rock",
        9 => "Glacier",
        10 => "Snow",
        11 => "Sandstone",
        12 => "Mud",
        13 => "Basalt",
        14 => "Ground",
        15 => "CrackedLava",
        16 => "Asphalt",
        17 => "Cobblestone",
        18 => "Ice",
        19 => "LeafyGrass",
        20 => "Salt",
        21 => "Limestone",
        22 => "Pavement",
        _ => return format!("Material#{id}"),
    };
    s.to_string()
}

fn dist_to_aabb(p: Vec3, min: Vec3, max: Vec3) -> f64 {
    let dx = if p.x < min.x {
        min.x - p.x
    } else if p.x > max.x {
        p.x - max.x
    } else {
        0.0
    };
    let dy = if p.y < min.y {
        min.y - p.y
    } else if p.y > max.y {
        p.y - max.y
    } else {
        0.0
    };
    let dz = if p.z < min.z {
        min.z - p.z
    } else if p.z > max.z {
        p.z - max.z
    } else {
        0.0
    };
    (dx * dx + dy * dy + dz * dz).sqrt()
}

/// Decode `Workspace.Terrain`'s `SmoothGrid` MIP-0 voxel chunks.
///
/// Returns an empty list gracefully if the place has no `Terrain` instance or
/// the loaded offsets file lacks `Terrain.SmoothGrid` / `SmoothGrid.*` entries.
pub fn collect_terrain_voxels<R: MemReader>(
    mem: &R,
    offsets: &Offsets,
    data_model: u64,
    query: &TerrainQuery,
) -> Result<Vec<TerrainVoxel>> {
    let terrain = match datamodel::resolve_path(mem, offsets, data_model, "Workspace.Terrain") {
        Ok(addr) => addr,
        Err(Error::PathNotFound { .. }) => return Ok(Vec::new()),
        Err(err) => return Err(err),
    };

    let (
        Some(sg_off),
        Some(head_off),
        Some(size_off),
        Some(key_off),
        Some(idx_off),
        Some(data_off),
        Some(dim_off),
        Some(sub_cnt_off),
    ) = (
        direct_offset(offsets, "Terrain", "SmoothGrid"),
        direct_offset(offsets, "SmoothGrid", "ChunkMapHead"),
        direct_offset(offsets, "SmoothGrid", "ChunkMapSize"),
        direct_offset(offsets, "SmoothGrid", "NodeKey"),
        direct_offset(offsets, "SmoothGrid", "NodeMip0Index"),
        direct_offset(offsets, "SmoothGrid", "NodeMip0Data"),
        direct_offset(offsets, "SmoothGrid", "NodeMip0Dim"),
        direct_offset(offsets, "SmoothGrid", "NodeMip0SubCount"),
    )
    else {
        return Ok(Vec::new());
    };

    let sg = mem.read_u64(terrain + sg_off)?;
    if sg < MIN_VALID_PTR {
        return Ok(Vec::new());
    }
    let head = mem.read_u64(sg + head_off)?;
    let count = mem.read_u64(sg + size_off)?;
    if head < MIN_VALID_PTR || count == 0 {
        return Ok(Vec::new());
    }
    let max_chunks = (count as usize).min(MAX_TERRAIN_CHUNKS);

    let voxel_half_diag = (VOXEL_SIZE * 0.5) * 3.0_f64.sqrt();
    let chunk_world = f64::from(CHUNK_DIM) * VOXEL_SIZE;

    let mut out = Vec::new();
    let mut visited = HashSet::new();
    let mut cur = mem.read_u64(head)?;

    while cur >= MIN_VALID_PTR
        && cur != head
        && visited.len() < max_chunks
        && out.len() < query.max_voxels
    {
        if !visited.insert(cur) {
            break;
        }
        let Ok(next) = mem.read_u64(cur) else {
            break;
        };

        let Some(key_buf) = read_bytes_array::<12, _>(mem, cur + key_off) else {
            cur = next;
            continue;
        };
        let cx = i32::from_le_bytes(key_buf[0..4].try_into().expect("4 bytes"));
        let cy = i32::from_le_bytes(key_buf[4..8].try_into().expect("4 bytes"));
        let cz = i32::from_le_bytes(key_buf[8..12].try_into().expect("4 bytes"));

        if let (Some(center), Some(radius)) = (query.center, query.radius) {
            let min = Vec3 {
                x: f64::from(cx) * chunk_world,
                y: f64::from(cy) * chunk_world,
                z: f64::from(cz) * chunk_world,
            };
            let max = Vec3 {
                x: min.x + chunk_world,
                y: min.y + chunk_world,
                z: min.z + chunk_world,
            };
            if dist_to_aabb(center, min, max) > radius {
                cur = next;
                continue;
            }
        }

        let (Ok(idx_ptr), Ok(data_ptr), Some(dim_b), Some(sub_b)) = (
            mem.read_u64(cur + idx_off),
            mem.read_u64(cur + data_off),
            read_bytes_array::<4, _>(mem, cur + dim_off),
            read_bytes_array::<4, _>(mem, cur + sub_cnt_off),
        ) else {
            cur = next;
            continue;
        };
        let dim = u32::from_le_bytes(dim_b);
        let sub_cnt = u32::from_le_bytes(sub_b);
        if dim != CHUNK_DIM as u32 || idx_ptr < MIN_VALID_PTR || sub_cnt > MAX_SUB_STRIPS {
            cur = next;
            continue;
        }

        let mut idx_buf = [0u8; 32 * 32 * 2];
        if mem.read_bytes(idx_ptr, &mut idx_buf).is_err() {
            cur = next;
            continue;
        }

        let data_buf = if sub_cnt > 0 && data_ptr >= MIN_VALID_PTR {
            let mut buf = vec![0u8; sub_cnt as usize * 128];
            if mem.read_bytes(data_ptr, &mut buf).is_err() {
                cur = next;
                continue;
            }
            Some(buf)
        } else {
            None
        };

        'chunk: for y in 0..CHUNK_DIM {
            let wy = (f64::from(cy * CHUNK_DIM + y) + 0.5) * VOXEL_SIZE;
            for z in 0..CHUNK_DIM {
                let idx_pos = ((y * CHUNK_DIM + z) * 2) as usize;
                let entry = u16::from_le_bytes([idx_buf[idx_pos], idx_buf[idx_pos + 1]]);
                if entry == 0 {
                    continue;
                }
                let wz = (f64::from(cz * CHUNK_DIM + z) + 0.5) * VOXEL_SIZE;

                if (entry & 0x8000) != 0 {
                    let sidx = (entry & 0x7FFF) as usize;
                    let Some(ref data) = data_buf else {
                        continue;
                    };
                    if sidx >= sub_cnt as usize {
                        continue;
                    }
                    let strip = &data[sidx * 128..(sidx + 1) * 128];
                    for x in 0..CHUNK_DIM {
                        let c = &strip[(x as usize) * 4..];
                        let mat = c[0];
                        let occ_raw = c[1];
                        let w_raw = c[2];
                        // c[3] is padding (e.g. 0x65 on empty Air cells) — ignore it.
                        if mat == 0 && w_raw == 0 {
                            continue;
                        }
                        let (occupancy, water_occupancy) = if mat == 1 {
                            (0.0, f32::from(occ_raw) / 255.0)
                        } else {
                            (f32::from(occ_raw) / 255.0, f32::from(w_raw) / 255.0)
                        };
                        if occupancy.max(water_occupancy) < query.min_occupancy {
                            continue;
                        }
                        let wx = (f64::from(cx * CHUNK_DIM + x) + 0.5) * VOXEL_SIZE;
                        if let (Some(center), Some(radius)) = (query.center, query.radius) {
                            let dx = wx - center.x;
                            let dy = wy - center.y;
                            let dz = wz - center.z;
                            if (dx * dx + dy * dy + dz * dz).sqrt() > radius + voxel_half_diag {
                                continue;
                            }
                        }
                        out.push(TerrainVoxel {
                            x: wx,
                            y: wy,
                            z: wz,
                            material_id: mat,
                            material: terrain_material_name(mat),
                            occupancy,
                            water_occupancy,
                        });
                        if out.len() >= query.max_voxels {
                            break 'chunk;
                        }
                    }
                } else {
                    // Constant uniform strip.
                    let mat = (entry & 0xFF) as u8;
                    if mat == 0 {
                        continue;
                    }
                    let (occupancy, water_occupancy): (f32, f32) =
                        if mat == 1 { (0.0, 1.0) } else { (1.0, 0.0) };
                    if occupancy.max(water_occupancy) < query.min_occupancy {
                        continue;
                    }
                    for x in 0..CHUNK_DIM {
                        let wx = (f64::from(cx * CHUNK_DIM + x) + 0.5) * VOXEL_SIZE;
                        if let (Some(center), Some(radius)) = (query.center, query.radius) {
                            let dx = wx - center.x;
                            let dy = wy - center.y;
                            let dz = wz - center.z;
                            if (dx * dx + dy * dy + dz * dz).sqrt() > radius + voxel_half_diag {
                                continue;
                            }
                        }
                        out.push(TerrainVoxel {
                            x: wx,
                            y: wy,
                            z: wz,
                            material_id: mat,
                            material: terrain_material_name(mat),
                            occupancy,
                            water_occupancy,
                        });
                        if out.len() >= query.max_voxels {
                            break 'chunk;
                        }
                    }
                }
            }
        }

        cur = next;
    }

    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::Error;
    use crate::offsets::{ClassProperties, PropertiesSection};
    use std::collections::BTreeMap;

    #[derive(Default)]
    struct MockMem {
        regions: BTreeMap<u64, Vec<u8>>,
    }

    impl MockMem {
        fn alloc(&mut self, addr: u64, len: usize) -> &mut Self {
            self.regions.insert(addr, vec![0u8; len]);
            self
        }

        fn put(&mut self, addr: u64, bytes: &[u8]) {
            let (start, region) = self
                .regions
                .range_mut(..=addr)
                .next_back()
                .expect("no region covers addr");
            let off = (addr - *start) as usize;
            region[off..off + bytes.len()].copy_from_slice(bytes);
        }

        fn set_u8(&mut self, addr: u64, v: u8) {
            self.put(addr, &[v]);
        }

        fn set_u32(&mut self, addr: u64, v: u32) {
            self.put(addr, &v.to_le_bytes());
        }

        fn set_u64(&mut self, addr: u64, v: u64) {
            self.put(addr, &v.to_le_bytes());
        }

        fn set_f32(&mut self, addr: u64, v: f32) {
            self.put(addr, &v.to_le_bytes());
        }

        fn set_sso(&mut self, addr: u64, s: &str) {
            let mut buf = [0u8; 0x20];
            buf[..s.len()].copy_from_slice(s.as_bytes());
            buf[0x10..0x18].copy_from_slice(&(s.len() as u64).to_le_bytes());
            self.put(addr, &buf);
        }
    }

    impl MemReader for MockMem {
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

    fn test_offsets() -> Offsets {
        let mut properties: PropertiesSection = BTreeMap::new();
        let mut bp: ClassProperties = BTreeMap::new();
        bp.insert("Primitive".into(), PropertyOffset::Direct(0x178));
        bp.insert("Transparency".into(), PropertyOffset::Direct(0x118));
        bp.insert(
            "CFrame".into(),
            PropertyOffset::Via {
                offset: 0xB0,
                via: "Primitive".into(),
            },
        );
        bp.insert(
            "Size".into(),
            PropertyOffset::Via {
                offset: 0x1C4,
                via: "Primitive".into(),
            },
        );
        bp.insert(
            "Anchored".into(),
            PropertyOffset::Via {
                offset: 0x1B0,
                via: "Primitive".into(),
            },
        );
        bp.insert(
            "CanCollide".into(),
            PropertyOffset::Via {
                offset: 0x1BE,
                via: "Primitive".into(),
            },
        );
        properties.insert("BasePart".into(), bp);

        Offsets {
            children_container: 0x70,
            name_container: 0x68,
            name_field: 0,
            class_descriptor: 0x18,
            class_name_field: 8,
            parent: Some(0x60),
            fake_data_model_pointer: None,
            fake_data_model_to_data_model: None,
            game_id: None,
            place_id: None,
            properties,
        }
    }

    struct WorldBuilder {
        mem: MockMem,
        next_str: u64,
        next_desc: u64,
        next_list: u64,
    }

    impl WorldBuilder {
        fn new() -> Self {
            let mut mem = MockMem::default();
            mem.alloc(0x70_0000, 0x10_000)
                .alloc(0x80_0000, 0x10_000)
                .alloc(0x90_0000, 0x10_000);
            Self {
                mem,
                next_str: 0x70_0000,
                next_desc: 0x80_0000,
                next_list: 0x90_0000,
            }
        }

        fn make_inst(&mut self, addr: u64, name: &str, class: &str) {
            self.mem.alloc(addr, 0x300);
            let na = self.next_str;
            self.next_str += 0x40;
            let ca = self.next_str;
            self.next_str += 0x40;
            let da = self.next_desc;
            self.next_desc += 0x20;
            self.mem.set_sso(na, name);
            self.mem.set_sso(ca, class);
            self.mem.set_u64(da + 8, ca);
            self.mem.set_u64(addr + 0x18, da);
            self.mem.set_u64(addr + 0x68, na);
        }

        fn set_children(&mut self, parent: u64, children: &[u64]) {
            let container = self.next_list;
            let arr = container + 0x20;
            self.next_list += 0x20 + (children.len() as u64 + 1) * 16;
            self.mem.set_u64(parent + 0x70, container);
            self.mem.set_u64(container, arr);
            self.mem
                .set_u64(container + 8, arr + children.len() as u64 * 16);
            for (i, &c) in children.iter().enumerate() {
                self.mem.set_u64(arr + i as u64 * 16, c);
                self.mem.set_u64(arr + i as u64 * 16 + 8, 1);
            }
        }

        #[allow(clippy::too_many_arguments)]
        fn make_part(
            &mut self,
            addr: u64,
            prim: u64,
            name: &str,
            class: &str,
            pos: [f32; 3],
            size: [f32; 3],
            transparency: f32,
            anchored: bool,
            can_collide: bool,
        ) {
            self.make_inst(addr, name, class);
            self.mem.alloc(prim, 0x300);
            self.mem.set_u64(addr + 0x178, prim);
            self.mem.set_f32(addr + 0x118, transparency);
            // Identity rotation
            self.mem.set_f32(prim + 0xB0, 1.0);
            self.mem.set_f32(prim + 0xC0, 1.0);
            self.mem.set_f32(prim + 0xD0, 1.0);
            self.mem.set_f32(prim + 0xD4, pos[0]);
            self.mem.set_f32(prim + 0xD8, pos[1]);
            self.mem.set_f32(prim + 0xDC, pos[2]);
            self.mem.set_f32(prim + 0x1C4, size[0]);
            self.mem.set_f32(prim + 0x1C8, size[1]);
            self.mem.set_f32(prim + 0x1CC, size[2]);
            self.mem
                .set_u64(prim + 0x1B0, if anchored { 0x00 } else { 0x20 });
            self.mem
                .set_u8(prim + 0x1BE, if can_collide { 0x3F } else { 0x3D });
        }
    }

    fn build_sample_world() -> (MockMem, Offsets, u64) {
        let mut wb = WorldBuilder::new();
        wb.make_inst(0x10_0000, "DataModel", "DataModel");
        wb.make_inst(0x11_0000, "Workspace", "Workspace");
        // Reallocate Workspace larger to hold +0x430 (World pointer).
        let ws_copy = wb.mem.regions.get(&0x11_0000).unwrap().clone();
        let mut ws_big = vec![0u8; 0x600];
        ws_big[..ws_copy.len()].copy_from_slice(&ws_copy);
        wb.mem.regions.insert(0x11_0000, ws_big);
        // Huge baseplate centered far away, must survive radius check!
        wb.make_part(
            0x12_0000,
            0x22_0000,
            "Baseplate",
            "Part",
            [120.0, -10.0, 0.0],
            [512.0, 20.0, 512.0],
            0.0,
            true,
            true,
        );
        // Near solid wedge.
        wb.make_part(
            0x13_0000,
            0x23_0000,
            "Ramp",
            "WedgePart",
            [10.0, 2.0, 0.0],
            [4.0, 4.0, 8.0],
            0.5,
            true,
            true,
        );
        // Near non-collidable part.
        wb.make_part(
            0x14_0000,
            0x24_0000,
            "Ghost",
            "Part",
            [5.0, 2.0, 0.0],
            [4.0, 4.0, 4.0],
            0.25,
            true,
            false,
        );
        // Distant small part outside radius.
        wb.make_part(
            0x15_0000,
            0x25_0000,
            "FarAway",
            "Part",
            [500.0, 2.0, 0.0],
            [2.0, 2.0, 2.0],
            0.0,
            true,
            true,
        );
        // Excluded character subtree.
        wb.make_inst(0x16_0000, "MyPlayer", "Model");
        wb.make_part(
            0x17_0000,
            0x27_0000,
            "Root",
            "Part",
            [0.0, 3.0, 0.0],
            [2.0, 2.0, 1.0],
            1.0,
            false,
            true,
        );
        wb.set_children(0x16_0000, &[0x17_0000]);
        wb.set_children(
            0x11_0000,
            &[0x12_0000, 0x13_0000, 0x14_0000, 0x15_0000, 0x16_0000],
        );
        wb.set_children(0x10_0000, &[0x11_0000]);
        (wb.mem, test_offsets(), 0x10_0000)
    }

    #[test]
    fn collects_subclasses_filters_radius_excludes_and_collidable() {
        let (mem, offsets, dm) = build_sample_world();

        // Full snapshot includes Baseplate, Ramp, Ghost, FarAway, and player root.
        let all = collect_parts(&mem, &offsets, dm, &PartsQuery::default()).unwrap();
        assert_eq!(all.len(), 5);
        assert!(all
            .iter()
            .any(|p| p.path == "Workspace.Ramp" && p.class == "WedgePart"));

        // Radius 50 around origin keeps huge Baseplate (half-diag ~362) and drops FarAway.
        let q = PartsQuery {
            center: Some(Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            }),
            radius: Some(50.0),
            exclude_prefixes: vec!["Workspace.MyPlayer".into()],
            only_collidable: true,
            ..Default::default()
        };
        let filtered = collect_parts(&mem, &offsets, dm, &q).unwrap();
        let paths: Vec<&str> = filtered.iter().map(|p| p.path.as_str()).collect();
        assert_eq!(paths, vec!["Workspace.Baseplate", "Workspace.Ramp"]);
        assert_eq!(filtered[0].can_collide, Some(true));
        assert!(filtered[0].anchored);
        assert!((filtered[1].transparency - 0.5).abs() < 1e-6);
    }

    #[test]
    fn exclude_prefix_checks_segment_boundary() {
        assert!(is_excluded("Workspace.Me", &["Workspace.Me".into()]));
        assert!(is_excluded("Workspace.Me.Head", &["Workspace.Me".into()]));
        assert!(!is_excluded("Workspace.Mech", &["Workspace.Me".into()]));
    }

    fn m5_offsets() -> Offsets {
        let mut offsets = test_offsets();
        let bp = offsets.properties.get_mut("BasePart").unwrap();
        bp.insert(
            "CollisionGroupId".into(),
            PropertyOffset::Via {
                offset: 0x1BD,
                via: "Primitive".into(),
            },
        );
        bp.insert(
            "Geometry".into(),
            PropertyOffset::Via {
                offset: 0x210,
                via: "Primitive".into(),
            },
        );

        let mut ws = ClassProperties::new();
        ws.insert("World".into(), PropertyOffset::Direct(0x430));
        ws.insert(
            "CollisionGroupTable".into(),
            PropertyOffset::Via {
                offset: 0x488,
                via: "World".into(),
            },
        );
        offsets.properties.insert("Workspace".into(), ws);

        let mut cgt = ClassProperties::new();
        cgt.insert("Names".into(), PropertyOffset::Direct(0x0));
        cgt.insert("Masks".into(), PropertyOffset::Direct(0x400));
        offsets.properties.insert("CollisionGroupTable".into(), cgt);

        let mut tmp = ClassProperties::new();
        tmp.insert("CollisionFidelity".into(), PropertyOffset::Direct(0x239));
        offsets.properties.insert("TriangleMeshPart".into(), tmp);

        let mut mg = ClassProperties::new();
        mg.insert("Size".into(), PropertyOffset::Direct(0x8));
        mg.insert("MeshData".into(), PropertyOffset::Direct(0x20));
        mg.insert("Scale".into(), PropertyOffset::Direct(0x28));
        mg.insert("Compound".into(), PropertyOffset::Direct(0x0));
        mg.insert("ChildrenBegin".into(), PropertyOffset::Direct(0x30));
        mg.insert("ChildrenEnd".into(), PropertyOffset::Direct(0x38));
        mg.insert("ChildStride".into(), PropertyOffset::Direct(0x80));
        mg.insert("ChildMargin".into(), PropertyOffset::Direct(0x10));
        mg.insert("ChildAabbMin".into(), PropertyOffset::Direct(0x60));
        mg.insert("ChildAabbMax".into(), PropertyOffset::Direct(0x70));
        offsets.properties.insert("MeshGeometry".into(), mg);

        let mut ter = ClassProperties::new();
        ter.insert("SmoothGrid".into(), PropertyOffset::Direct(0x278));
        offsets.properties.insert("Terrain".into(), ter);

        let mut sg = ClassProperties::new();
        sg.insert("ChunkMapHead".into(), PropertyOffset::Direct(0x30));
        sg.insert("ChunkMapSize".into(), PropertyOffset::Direct(0x38));
        sg.insert("NodeKey".into(), PropertyOffset::Direct(0x10));
        sg.insert("NodeMip0Index".into(), PropertyOffset::Direct(0x20));
        sg.insert("NodeMip0Data".into(), PropertyOffset::Direct(0x28));
        sg.insert("NodeMip0Dim".into(), PropertyOffset::Direct(0x30));
        sg.insert("NodeMip0SubCount".into(), PropertyOffset::Direct(0x34));
        offsets.properties.insert("SmoothGrid".into(), sg);

        offsets
    }

    #[test]
    fn collision_groups_and_filtering() {
        let mut wb = WorldBuilder::new();
        wb.make_inst(0x10_0000, "DataModel", "DataModel");
        wb.make_inst(0x11_0000, "Workspace", "Workspace");
        // Reallocate Workspace larger to hold +0x430 (World pointer).
        let ws_copy = wb.mem.regions.get(&0x11_0000).unwrap().clone();
        let mut ws_big = vec![0u8; 0x600];
        ws_big[..ws_copy.len()].copy_from_slice(&ws_copy);
        wb.mem.regions.insert(0x11_0000, ws_big);
        wb.make_part(
            0x12_0000,
            0x22_0000,
            "Passable",
            "Part",
            [0.0, 5.0, 0.0],
            [4.0, 10.0, 2.0],
            0.0,
            true,
            true,
        );
        wb.make_part(
            0x13_0000,
            0x23_0000,
            "Solid",
            "Part",
            [10.0, 5.0, 0.0],
            [4.0, 10.0, 2.0],
            0.0,
            true,
            true,
        );
        wb.mem.set_u8(0x22_0000 + 0x1BD, 1); // RbxKitPassable
        wb.mem.set_u8(0x23_0000 + 0x1BD, 2); // RbxKitSolid

        // World + CollisionGroupTable
        wb.mem.alloc(0x40_0000, 0x600);
        wb.mem.alloc(0x41_0000, 0x600);
        wb.mem.set_u64(0x11_0000 + 0x430, 0x40_0000);
        wb.mem.set_u64(0x40_0000 + 0x488, 0x41_0000);
        wb.mem.set_sso(0x41_0000, "Default");
        wb.mem.set_sso(0x41_0020, "RbxKitPassable");
        wb.mem.set_sso(0x41_0040, "RbxKitSolid");
        wb.mem.set_u32(0x41_0400, 0xFFFF_FFFD); // Default does not collide with 1
        wb.mem.set_u32(0x41_0404, 0xFFFF_FFFE); // Passable does not collide with 0
        wb.mem.set_u32(0x41_0408, 0xFFFF_FFFF); // Solid collides with all

        wb.set_children(0x11_0000, &[0x12_0000, 0x13_0000]);
        wb.set_children(0x10_0000, &[0x11_0000]);

        let offsets = m5_offsets();
        let table = read_collision_groups(&wb.mem, &offsets, 0x10_0000).unwrap();
        assert_eq!(table.groups.len(), 3);
        assert!(!table.collides(0, 1));
        assert!(table.collides(0, 2));
        assert_eq!(table.name_of(1), Some("RbxKitPassable"));

        let q = PartsQuery {
            only_collidable: true,
            collider_group: Some(0),
            ..Default::default()
        };
        let parts = collect_parts(&wb.mem, &offsets, 0x10_0000, &q).unwrap();
        assert_eq!(parts.len(), 1);
        assert_eq!(parts[0].path, "Workspace.Solid");
        assert_eq!(parts[0].collision_group_id, Some(2));
        assert_eq!(parts[0].collision_group.as_deref(), Some("RbxKitSolid"));
    }

    #[test]
    fn union_operation_hulls_precise_vs_box() {
        let mut wb = WorldBuilder::new();
        wb.make_inst(0x10_0000, "DataModel", "DataModel");
        wb.make_inst(0x11_0000, "Workspace", "Workspace");
        // Reallocate Workspace larger to hold +0x430 (World pointer).
        let ws_copy = wb.mem.regions.get(&0x11_0000).unwrap().clone();
        let mut ws_big = vec![0u8; 0x600];
        ws_big[..ws_copy.len()].copy_from_slice(&ws_copy);
        wb.mem.regions.insert(0x11_0000, ws_big);
        wb.make_part(
            0x12_0000,
            0x22_0000,
            "Arch_Precise",
            "UnionOperation",
            [68.0, 6.0, -65.0],
            [14.0, 12.0, 4.0],
            0.0,
            true,
            true,
        );
        wb.make_part(
            0x13_0000,
            0x23_0000,
            "Arch_Box",
            "UnionOperation",
            [28.0, 6.0, -65.0],
            [14.0, 12.0, 4.0],
            0.0,
            true,
            true,
        );
        wb.mem.set_u8(0x12_0000 + 0x239, 3); // PreciseConvexDecomposition
        wb.mem.set_u8(0x13_0000 + 0x239, 2); // Box

        // Geometry -> MeshData -> Compound -> 3 children (stride 0x80).
        wb.mem.alloc(0x50_0000, 0x100); // geom
        wb.mem.alloc(0x51_0000, 0x100); // mesh_data
        wb.mem.alloc(0x52_0000, 0x100); // compound
        wb.mem.alloc(0x53_0000, 0x180); // 3 children
        wb.mem.set_u64(0x22_0000 + 0x210, 0x50_0000);
        wb.mem.set_u64(0x23_0000 + 0x210, 0x50_0000); // Box should still skip hulls!
        wb.mem.set_f32(0x50_0008, 14.0);
        wb.mem.set_f32(0x50_000C, 12.0);
        wb.mem.set_f32(0x50_0010, 4.0);
        wb.mem.set_u64(0x50_0020, 0x51_0000);
        wb.mem.set_f32(0x50_0028, 1.0);
        wb.mem.set_f32(0x50_002C, 1.0);
        wb.mem.set_f32(0x50_0030, 1.0);
        wb.mem.set_u64(0x51_0000, 0x52_0000);
        wb.mem.set_u64(0x52_0030, 0x53_0000);
        wb.mem.set_u64(0x52_0038, 0x53_0180);

        let boxes = [
            (0.05f32, [3.95f32, -6.05, -2.05], [7.05f32, 6.05, 2.05]),
            (0.05f32, [-7.05f32, -6.05, -2.05], [-3.95f32, 6.05, 2.05]),
            (0.05f32, [-7.05f32, 1.95, -2.05], [7.05f32, 6.05, 2.05]),
        ];
        for (i, (m, mn, mx)) in boxes.iter().enumerate() {
            let base = 0x53_0000 + i as u64 * 0x80;
            wb.mem.set_f32(base + 0x10, *m);
            for k in 0..3 {
                wb.mem.set_f32(base + 0x60 + k * 4, mn[k as usize]);
                wb.mem.set_f32(base + 0x70 + k * 4, mx[k as usize]);
            }
        }

        wb.set_children(0x11_0000, &[0x12_0000, 0x13_0000]);
        wb.set_children(0x10_0000, &[0x11_0000]);

        let offsets = m5_offsets();
        let parts = collect_parts(&wb.mem, &offsets, 0x10_0000, &PartsQuery::default()).unwrap();
        let precise = parts
            .iter()
            .find(|p| p.path.ends_with("Arch_Precise"))
            .unwrap();
        assert_eq!(
            precise.collision_fidelity.as_deref(),
            Some("PreciseConvexDecomposition")
        );
        let hulls = precise.collision_hulls.as_ref().unwrap();
        assert_eq!(hulls.len(), 3);
        assert!((hulls[0].min.x - 4.0).abs() < 1e-4);
        assert!((hulls[0].max.x - 7.0).abs() < 1e-4);
        assert!((hulls[2].min.y - 2.0).abs() < 1e-4);

        let boxed = parts.iter().find(|p| p.path.ends_with("Arch_Box")).unwrap();
        assert_eq!(boxed.collision_fidelity.as_deref(), Some("Box"));
        assert!(boxed.collision_hulls.is_none());
    }

    #[test]
    fn terrain_smooth_grid_decodes_solid_water_mixed_air_and_uniform() {
        let mut wb = WorldBuilder::new();
        wb.make_inst(0x10_0000, "DataModel", "DataModel");
        wb.make_inst(0x11_0000, "Workspace", "Workspace");
        // Reallocate Workspace larger to hold +0x430 (World pointer).
        let ws_copy = wb.mem.regions.get(&0x11_0000).unwrap().clone();
        let mut ws_big = vec![0u8; 0x600];
        ws_big[..ws_copy.len()].copy_from_slice(&ws_copy);
        wb.mem.regions.insert(0x11_0000, ws_big);
        wb.make_inst(0x12_0000, "Terrain", "Terrain");
        wb.set_children(0x11_0000, &[0x12_0000]);
        wb.set_children(0x10_0000, &[0x11_0000]);

        // SmoothGrid @ 0x60_0000, head @ 0x61_0000, node @ 0x62_0000
        // idx table @ 0x63_0000 (2048 B), strip data @ 0x64_0000 (128 B * 1)
        wb.mem.alloc(0x60_0000, 0x100);
        wb.mem.alloc(0x61_0000, 0x40);
        wb.mem.alloc(0x62_0000, 0x80);
        wb.mem.alloc(0x63_0000, 2048);
        wb.mem.alloc(0x64_0000, 128);
        wb.mem.set_u64(0x12_0000 + 0x278, 0x60_0000);
        wb.mem.set_u64(0x60_0000 + 0x30, 0x61_0000);
        wb.mem.set_u64(0x60_0000 + 0x38, 1);
        wb.mem.set_u64(0x61_0000, 0x62_0000); // head->next = node
        wb.mem.set_u64(0x62_0000, 0x61_0000); // node->next = head
                                              // chunk (-1, 0, -1)
        wb.mem.put(0x62_0010, &(-1i32).to_le_bytes());
        wb.mem.put(0x62_0014, &0i32.to_le_bytes());
        wb.mem.put(0x62_0018, &(-1i32).to_le_bytes());
        wb.mem.set_u64(0x62_0020, 0x63_0000);
        wb.mem.set_u64(0x62_0028, 0x64_0000);
        wb.mem.put(0x62_0030, &32u32.to_le_bytes());
        wb.mem.put(0x62_0034, &1u32.to_le_bytes());

        // Strip 0 at y=0, z=0: entry = 0x8000
        wb.mem.put(0x63_0000, &0x8000u16.to_le_bytes());
        // x=0: solid Rock full (8, 255, 0, 0)
        wb.mem.put(0x64_0000, &[8, 255, 0, 0]);
        // x=1: water full (1, 255, 0, 0)
        wb.mem.put(0x64_0004, &[1, 255, 0, 0]);
        // x=2: mixed shoreline Grass + water (2, 64, 191, 0)
        wb.mem.put(0x64_0008, &[2, 64, 191, 0]);
        // x=3: Air with pad byte 0x65 (0, 0, 0, 0x65) -> must be skipped!
        wb.mem.put(0x64_000C, &[0, 0, 0, 0x65]);

        // Constant uniform Grass strip at y=0, z=1: entry = 0x0002 (no high bit)
        wb.mem.put(0x63_0002, &2u16.to_le_bytes());

        let offsets = m5_offsets();
        let voxels =
            collect_terrain_voxels(&wb.mem, &offsets, 0x10_0000, &TerrainQuery::default()).unwrap();
        // 3 voxels from strip 0 + 32 from uniform strip = 35
        assert_eq!(voxels.len(), 35);
        assert_eq!(voxels[0].material, "Rock");
        assert!((voxels[0].occupancy - 1.0).abs() < 1e-5);
        assert_eq!(voxels[0].water_occupancy, 0.0);
        assert_eq!(voxels[1].material, "Water");
        assert_eq!(voxels[1].occupancy, 0.0);
        assert!((voxels[1].water_occupancy - 1.0).abs() < 1e-5);
        assert_eq!(voxels[2].material, "Grass");
        assert!((voxels[2].occupancy - 64.0 / 255.0).abs() < 1e-4);
        assert!((voxels[2].water_occupancy - 191.0 / 255.0).abs() < 1e-4);

        // Radius 0.5 (plus voxel half-diag ~3.46 < 4.0) keeps only voxel 0 (-126, 2, -126)
        let q = TerrainQuery {
            center: Some(Vec3 {
                x: -126.0,
                y: 2.0,
                z: -126.0,
            }),
            radius: Some(0.5),
            ..Default::default()
        };
        let near = collect_terrain_voxels(&wb.mem, &offsets, 0x10_0000, &q).unwrap();
        assert_eq!(near.len(), 1);
        assert_eq!(near[0].material, "Rock");
    }

    #[test]
    fn motion_tracker_estimates_velocity_and_filters_noise_and_teleports() {
        use std::time::Duration;

        let make = |path: &str, x: f64| PartSnapshot {
            path: path.into(),
            class: "Part".into(),
            position: Vec3 { x, y: 3.0, z: 0.0 },
            rotation: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            size: Vec3 {
                x: 4.0,
                y: 4.0,
                z: 4.0,
            },
            transparency: 0.0,
            anchored: true,
            can_collide: Some(true),
            collision_group_id: Some(0),
            collision_group: None,
            collision_fidelity: None,
            collision_hulls: None,
            velocity: None,
        };

        let mut tracker = MotionTracker::new();
        assert!(tracker.is_empty());
        let t0 = Instant::now();
        let mut s1 = vec![
            make("Moving", 0.0),
            make("Jitter", 0.0),
            make("Teleport", 0.0),
        ];
        tracker.update(&mut s1, t0);
        assert!(s1.iter().all(|p| p.velocity.is_none()));
        assert!(!tracker.is_empty());

        let t1 = t0 + Duration::from_millis(200);
        let mut s2 = vec![
            make("Moving", 2.0),     // 10 studs/s
            make("Jitter", 0.01),    // 0.05 studs/s -> clamped to 0
            make("Teleport", 500.0), // 2500 studs/s -> ignored (None)
        ];
        tracker.update(&mut s2, t1);
        assert!((part_speed(&s2[0]) - 10.0).abs() < 1e-6);
        assert_eq!(part_speed(&s2[1]), 0.0);
        assert!(s2[1].velocity.is_some());
        assert!(s2[2].velocity.is_none());
    }
}
