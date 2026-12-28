//! Fast batch snapshot of `BasePart` geometry in the DataModel.
//!
//! Used by external navigation/pathfinding (`python/nav.py`) to capture
//! obstacles in a single session call instead of issuing thousands of
//! individual `get` requests. Pure safe Rust over [`MemReader`] — all field
//! offsets come from [`Offsets`]; nothing is hardcoded.

use std::collections::HashSet;

use serde::Serialize;

use crate::datamodel;
use crate::error::Result;
use crate::memory::MemReader;
use crate::offsets::{Offsets, PropertyOffset};
use crate::project::Vec3;
use crate::props;

/// Pointers below this are null-ish (matches `props.rs`).
const MIN_VALID_PTR: u64 = 0x1000;
/// Default cap on returned parts per snapshot.
pub const DEFAULT_MAX_PARTS: usize = 2000;
/// Safety cap on total instance nodes visited during one snapshot.
const MAX_VISITED_NODES: usize = 100_000;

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
        }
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
}

impl PartOffsets {
    fn from_offsets(offsets: &Offsets) -> Self {
        let direct = |name: &str| match offsets.property("BasePart", name) {
            Some(PropertyOffset::Direct(o)) => Some(*o),
            _ => None,
        };
        let cloned = |name: &str| offsets.property("BasePart", name).cloned();
        Self {
            primitive: direct("Primitive"),
            cframe: cloned("CFrame"),
            size: cloned("Size"),
            transparency: direct("Transparency"),
            anchored: cloned("Anchored"),
            can_collide: cloned("CanCollide"),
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

fn read_part_snapshot<R: MemReader>(
    mem: &R,
    po: &PartOffsets,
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

    Some(PartSnapshot {
        path,
        class,
        position,
        rotation,
        size,
        transparency,
        anchored,
        can_collide,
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
            if let Some(snap) = read_part_snapshot(mem, &po, addr, path.clone(), class, query) {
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
}
