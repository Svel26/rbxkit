//! Property decoders (docs/ARCHITECTURE.md §3.3).
//!
//! Decodes M1-scope properties from live client memory. Two ingredients:
//!
//! 1. **Offsets** — verified per-class property offsets from the loaded
//!    `offsets/<clientVersion>.json` (`properties` section). Nothing is
//!    hardcoded; a missing `(class, property)` pair means `supported: false`.
//! 2. **Type metadata** — a Rust type table (property name → byte layout).
//!    Types are stable across client versions, offsets are not, so the type
//!    table legitimately lives in code.
//!
//! Output contract: docs/ARCHITECTURE.md §5.2 —
//! `{"path","property","supported":true,"type","value"}` or exactly
//! `{"supported":false,"class","property"}`.
//!
//! Layout facts verified live 2026-12-28 on `version-52ce6b53b208434f`
//! (Arsenal / Murder Mystery 2 / Super Hero Tycoon; see the offset file's
//! `verifiedLive` note):
//! - CFrame = 36 bytes of rotation (9×f32, memory order) + position 3×f32
//!   at `+0x24`.
//! - `BasePart.Color` = u8×3 (0..255) → `{r,g,b}` floats ÷255.
//! - `BasePart.Anchored` = `(prim[0x1B0] & 0x20) == 0` (bit inverted).
//! - `BasePart.CanCollide` = `(prim[0x1BE] & 0x02) != 0` (verified live on harness place).
//! - `BasePart.Material` = u16 sparse enum at prim+0x256.
//! - `Camera.FieldOfView` = f32 stored in **radians** → reported in degrees.
//! - `Player.UserId` = u64; `Player.Neutral` = u8 flag.
//! - Via anchors (`Primitive`, `World`) have no type of their own →
//!   `supported: false` if requested directly.

use serde::Serialize;
use serde_json::{json, Value};

use crate::datamodel;
use crate::error::{Error, Result};
use crate::memory::MemReader;
use crate::offsets::{Offsets, PropertyOffset};

/// Pointers below this are null-ish (same guard as the memory layer).
const MIN_VALID_PTR: u64 = 0x1000;
/// Via-anchor chains longer than this are a bug, not a layout.
const MAX_VIA_DEPTH: usize = 4;
/// Parent-chain walks stop here (cycle guard; real chains are far shorter).
const MAX_PARENT_WALK: usize = 64;

/// Result of a property read (docs/ARCHITECTURE.md §5.2).
///
/// `Supported` carries the decoded value; `Unsupported` is the exact
/// three-key shape for properties no decoder covers for this client version.
#[derive(Debug, Clone, Serialize)]
#[serde(untagged)]
pub enum GetResult {
    /// Decoded property value.
    Supported {
        path: String,
        property: String,
        supported: bool,
        r#type: String,
        value: Value,
    },
    /// No decoder for this `(class, property)` on this client version.
    Unsupported {
        supported: bool,
        class: String,
        property: String,
    },
}

impl GetResult {
    fn supported(path: &str, property: &str, r#type: &str, value: Value) -> Self {
        GetResult::Supported {
            path: path.to_string(),
            property: property.to_string(),
            supported: true,
            r#type: r#type.to_string(),
            value,
        }
    }

    fn unsupported(class: &str, property: &str) -> Self {
        GetResult::Unsupported {
            supported: false,
            class: class.to_string(),
            property: property.to_string(),
        }
    }
}

/// Read one property of the instance at dot-separated `path` (root-relative,
/// e.g. `Workspace.Baseplate`). `path` may be empty (the DataModel root).
///
/// Trailing path segments that name instance-reference *properties* instead
/// of children (`Workspace.CurrentCamera`) are moved into the property chain
/// automatically, and `property` itself may be a chain like
/// `Character.Head.Position`.
pub fn get<R: MemReader>(
    mem: &R,
    offsets: &Offsets,
    data_model: u64,
    path: &str,
    property: &str,
) -> Result<GetResult> {
    // Resolve greedily: a trailing segment that is not a child may still be
    // an instance-reference property. Drop it into the property chain until
    // the path resolves (live: CurrentCamera is a Workspace property, not a
    // child).
    let mut path = path.to_string();
    let mut property = property.to_string();
    let addr = loop {
        match datamodel::resolve_path(mem, offsets, data_model, &path) {
            Ok(addr) => break addr,
            Err(Error::PathNotFound { .. }) if path.contains('.') => {
                let (parent, dropped) = path.rsplit_once('.').expect("dot just checked");
                let next_path = parent.to_string();
                let next_property = format!("{dropped}.{property}");
                path = next_path;
                property = next_property;
            }
            Err(err) => return Err(err),
        }
    };
    read_property(mem, offsets, &path, addr, &property)
}

/// Read `property` — possibly a dot-separated instance-reference chain such
/// as `Character.Head.Position` — on the instance at `addr` (dot-path
/// `path`, echoed verbatim into the §5.2 output).
pub(crate) fn read_property<R: MemReader>(
    mem: &R,
    offsets: &Offsets,
    path: &str,
    addr: u64,
    property: &str,
) -> Result<GetResult> {
    // Intermediate chain segments descend through a child instance or an
    // instance-reference property (including `Parent`).
    if let Some((head, tail)) = property.split_once('.') {
        let child_path = if path.is_empty() {
            head.to_string()
        } else {
            format!("{path}.{head}")
        };
        let missing = || Error::PathNotFound {
            parent: path.to_string(),
            segment: head.to_string(),
        };
        // Children first: a path segment always wins over a same-named
        // property (matches resolve_path semantics).
        if let Some(child) = child_named(mem, offsets, addr, head)? {
            return read_property(mem, offsets, &child_path, child, tail);
        }
        if head == "Parent" {
            let Some(parent_offset) = offsets.parent else {
                return Err(missing());
            };
            let parent = mem.read_u64(addr + parent_offset)?;
            if parent < MIN_VALID_PTR {
                return Err(missing());
            }
            return read_property(mem, offsets, &child_path, parent, tail);
        }
        let class = datamodel::read_class(mem, offsets, addr)?;
        let Some((effective_class, prop_offset)) = resolve_property(offsets, &class, head) else {
            return Err(missing());
        };
        // Only instance references can be descended into.
        if !matches!(
            value_spec(effective_class, head),
            Some(ValueSpec::InstanceRef)
        ) {
            return Err(missing());
        }
        let Some(slot) = resolve_address(mem, offsets, addr, effective_class, prop_offset, 0)?
        else {
            return Err(missing());
        };
        // Instance-reference slots hold the target instance's pointer.
        let next = mem.read_u64(slot)?;
        if next < MIN_VALID_PTR {
            return Err(missing());
        }
        return read_property(mem, offsets, &child_path, next, tail);
    }

    let class = datamodel::read_class(mem, offsets, addr)?;
    if class.is_empty() {
        return Err(Error::Other(format!(
            "cannot read the class of '{path}' — offsets stale or instance GC'd?"
        )));
    }

    // Instance-chain properties need no per-class offsets.
    match property {
        "Name" => {
            let name = datamodel::read_name(mem, offsets, addr)?;
            return Ok(GetResult::supported(
                path,
                property,
                "string",
                Value::String(name),
            ));
        }
        "ClassName" => {
            return Ok(GetResult::supported(
                path,
                property,
                "string",
                Value::String(class),
            ));
        }
        "Parent" => {
            if offsets.parent.is_none() {
                return Ok(GetResult::unsupported(&class, property));
            }
            let value = read_parent_ref(mem, offsets, addr)?;
            return Ok(GetResult::supported(path, property, "Instance", value));
        }
        _ => {}
    }

    // Per-class offset lookup (with BasePart hierarchy resolution), then the
    // type table. Either miss → unsupported (never guessed).
    let Some((effective_class, prop_offset)) = resolve_property(offsets, &class, property) else {
        return Ok(GetResult::unsupported(&class, property));
    };
    let Some(spec) = value_spec(effective_class, property) else {
        return Ok(GetResult::unsupported(&class, property));
    };

    let Some(address) = resolve_address(mem, offsets, addr, effective_class, prop_offset, 0)?
    else {
        // Via subobject pointer is null (e.g. a part without a Primitive).
        return Ok(GetResult::supported(
            path,
            property,
            spec.type_name(),
            Value::Null,
        ));
    };
    let value = read_value(mem, offsets, &spec, address)?;
    Ok(GetResult::supported(
        path,
        property,
        spec.type_name(),
        value,
    ))
}

/// BasePart subclasses whose verified BasePart offsets apply unchanged.
/// (Type metadata, not offsets — stable across client versions.)
const BASE_PART_SUBCLASSES: &[&str] = &[
    "Part",
    "MeshPart",
    "WedgePart",
    "CornerWedgePart",
    "TrussPart",
    "UnionOperation",
    "Cylinder",
    "Seat",
    "VehicleSeat",
    "SpawnLocation",
];

/// Returns `true` if `class` is `BasePart` or one of its known subclasses.
pub fn is_base_part_class(class: &str) -> bool {
    class == "BasePart" || BASE_PART_SUBCLASSES.contains(&class)
}

/// Concrete `GuiObject` subclasses that inherit `GuiObject` and `GuiBase2D`
/// properties (`Visible`, `Active`, `AbsolutePosition`, `AbsoluteSize`, ...).
const GUI_OBJECT_SUBCLASSES: &[&str] = &[
    "Frame",
    "TextButton",
    "ImageButton",
    "TextLabel",
    "ImageLabel",
    "ScrollingFrame",
    "TextBox",
    "ViewportFrame",
    "CanvasGroup",
    "VideoFrame",
];

/// Classes that inherit `GuiBase2D` properties (`AbsolutePosition`,
/// `AbsoluteSize`, `AbsoluteRotation`).
const GUI_BASE_2D_SUBCLASSES: &[&str] = &[
    "Frame",
    "TextButton",
    "ImageButton",
    "TextLabel",
    "ImageLabel",
    "ScrollingFrame",
    "TextBox",
    "ViewportFrame",
    "CanvasGroup",
    "VideoFrame",
    "ScreenGui",
    "BillboardGui",
    "SurfaceGui",
    "GuiObject",
    "GuiBase2D",
];

/// Resolve `(class, property)` to an offset: exact class hit first, then
/// `BasePart`, `GuiObject`, or `GuiBase2D` base classes. Returns the class the
/// offsets belong to (needed for via-anchor lookups on subclasses).
fn resolve_property<'a>(
    offsets: &'a Offsets,
    class: &'a str,
    property: &str,
) -> Option<(&'a str, &'a PropertyOffset)> {
    if let Some(prop) = offsets.property(class, property) {
        return Some((class, prop));
    }
    if BASE_PART_SUBCLASSES.contains(&class) {
        if let Some(prop) = offsets.property("BasePart", property) {
            return Some(("BasePart", prop));
        }
    }
    if GUI_OBJECT_SUBCLASSES.contains(&class) {
        if let Some(prop) = offsets.property("GuiObject", property) {
            return Some(("GuiObject", prop));
        }
    }
    if GUI_BASE_2D_SUBCLASSES.contains(&class) {
        if let Some(prop) = offsets.property("GuiBase2D", property) {
            return Some(("GuiBase2D", prop));
        }
    }
    None
}

/// Find a child of `addr` named `segment` (first match, in slot order).
fn child_named<R: MemReader>(
    mem: &R,
    offsets: &Offsets,
    addr: u64,
    segment: &str,
) -> Result<Option<u64>> {
    for child in datamodel::read_children(mem, offsets, addr)? {
        if let Ok(name) = datamodel::read_name(mem, offsets, child) {
            if name == segment {
                return Ok(Some(child));
            }
        }
    }
    Ok(None)
}

/// How to interpret the bytes at a resolved property address.
enum ValueSpec {
    Float32,
    Float64,
    Int64,
    UInt64,
    /// u8 flag (`!= 0` → true).
    BoolByte,
    /// `BasePart.Anchored`: u64 flag word, bit 5 inverted (verified layout).
    AnchoredBit,
    /// `BasePart.CanCollide`: u8 `PrimitiveFlags`, bit 1 normal (`0x02`, verified live).
    CanCollideBit,
    /// u8×3 color scaled to 0..1 (`BasePart.Color`).
    Color3U8,
    /// 3×f32 color, used as-is (`Lighting.Ambient` & co, `Color3Value`).
    Color3F32,
    Vector2F32,
    Vector3F32,
    CFrame,
    /// CFrame shape with the position zeroed (`BasePart.Rotation`).
    CFrameRotationOnly,
    /// f32 stored in radians, reported in degrees (`Camera.FieldOfView`).
    FieldOfView,
    Material,
    CameraType,
    InstanceRef,
    StringSso,
}

impl ValueSpec {
    fn type_name(&self) -> &'static str {
        match self {
            ValueSpec::Float32 | ValueSpec::FieldOfView => "float",
            ValueSpec::Float64 => "number",
            ValueSpec::Int64 | ValueSpec::UInt64 => "int",
            ValueSpec::BoolByte | ValueSpec::AnchoredBit | ValueSpec::CanCollideBit => "bool",
            ValueSpec::Color3U8 | ValueSpec::Color3F32 => "Color3",
            ValueSpec::Vector2F32 => "Vector2",
            ValueSpec::Vector3F32 => "Vector3",
            ValueSpec::CFrame | ValueSpec::CFrameRotationOnly => "CFrame",
            ValueSpec::Material => "Material",
            ValueSpec::CameraType => "CameraType",
            ValueSpec::InstanceRef => "Instance",
            ValueSpec::StringSso => "string",
        }
    }
}

/// Type table: `(canonical_class, property)` → byte layout. Scoped by class
/// so unrelated classes sharing a property name (e.g. `BillboardGui.Size`,
/// `Beam.Transparency`, `Atmosphere.Color`) report `supported: false` instead
/// of decoding garbage.
fn value_spec(class: &str, property: &str) -> Option<ValueSpec> {
    let canonical = if BASE_PART_SUBCLASSES.contains(&class) {
        "BasePart"
    } else {
        class
    };
    Some(match (canonical, property) {
        // ValueBase subclasses
        ("StringValue", "Value") => ValueSpec::StringSso,
        ("NumberValue", "Value") => ValueSpec::Float64,
        ("BoolValue", "Value") => ValueSpec::BoolByte,
        ("IntValue", "Value") => ValueSpec::Int64,
        ("Vector3Value", "Value") => ValueSpec::Vector3F32,
        ("Color3Value", "Value") => ValueSpec::Color3F32,
        ("CFrameValue", "Value") => ValueSpec::CFrame,
        ("ObjectValue", "Value") => ValueSpec::InstanceRef,
        // BasePart (and subclasses via `canonical`)
        ("BasePart", "CFrame") => ValueSpec::CFrame,
        ("BasePart", "Position") => ValueSpec::Vector3F32,
        ("BasePart", "Rotation") => ValueSpec::CFrameRotationOnly,
        ("BasePart", "Size") => ValueSpec::Vector3F32,
        ("BasePart", "Color") => ValueSpec::Color3U8,
        ("BasePart", "Transparency") => ValueSpec::Float32,
        ("BasePart", "Anchored") => ValueSpec::AnchoredBit,
        ("BasePart", "CanCollide") => ValueSpec::CanCollideBit,
        ("BasePart", "Material") => ValueSpec::Material,
        // Humanoid
        ("Humanoid", "Health" | "MaxHealth" | "WalkSpeed" | "JumpPower") => ValueSpec::Float32,
        // Player / Players
        ("Player", "UserId") => ValueSpec::UInt64,
        ("Player", "Neutral") => ValueSpec::BoolByte,
        ("Player", "Team" | "Character") => ValueSpec::InstanceRef,
        ("Players", "LocalPlayer") => ValueSpec::InstanceRef,
        // Workspace
        ("Workspace", "CurrentCamera") => ValueSpec::InstanceRef,
        ("Workspace", "FallenPartsDestroyHeight") => ValueSpec::Float32,
        ("Workspace", "DistributedGameTime") => ValueSpec::Float64,
        // Lighting
        ("Lighting", "Ambient" | "OutdoorAmbient") => ValueSpec::Color3F32,
        ("Lighting", "Brightness") => ValueSpec::Float32,
        // Camera
        ("Camera", "CFrame") => ValueSpec::CFrame,
        ("Camera", "Position") => ValueSpec::Vector3F32,
        ("Camera", "Rotation") => ValueSpec::CFrameRotationOnly,
        ("Camera", "FieldOfView") => ValueSpec::FieldOfView,
        ("Camera", "CameraType") => ValueSpec::CameraType,
        // GuiBase2D / GuiObject / Text* / GuiService
        ("GuiBase2D", "AbsolutePosition" | "AbsoluteSize") => ValueSpec::Vector2F32,
        ("GuiBase2D", "AbsoluteRotation") => ValueSpec::Float32,
        ("GuiObject", "Visible" | "Active" | "Interactable") => ValueSpec::BoolByte,
        ("GuiObject", "BackgroundTransparency") => ValueSpec::Float32,
        ("TextButton" | "TextLabel", "Text" | "ContentText") => ValueSpec::StringSso,
        ("TextBox", "ContentText") => ValueSpec::StringSso,
        ("GuiService", "CoreUISafeAreaInsetTopLeft" | "CoreUISafeAreaInsetBottomRight") => {
            ValueSpec::Vector2F32
        }
        (cls, "AbsolutePosition" | "AbsoluteSize") if GUI_BASE_2D_SUBCLASSES.contains(&cls) => {
            ValueSpec::Vector2F32
        }
        (cls, "AbsoluteRotation") if GUI_BASE_2D_SUBCLASSES.contains(&cls) => ValueSpec::Float32,
        (cls, "Visible" | "Active" | "Interactable") if GUI_OBJECT_SUBCLASSES.contains(&cls) => {
            ValueSpec::BoolByte
        }
        (cls, "BackgroundTransparency") if GUI_OBJECT_SUBCLASSES.contains(&cls) => {
            ValueSpec::Float32
        }
        _ => return None,
    })
}

/// `Material` enum (u16, sparse — verified values, not the Roblox API enum).
const MATERIAL_NAMES: &[(u64, &str)] = &[
    (256, "Plastic"),
    (272, "SmoothPlastic"),
    (288, "Neon"),
    (512, "Wood"),
    (528, "WoodPlanks"),
    (784, "Marble"),
    (788, "Basalt"),
    (800, "Slate"),
    (804, "CrackedLava"),
    (816, "Concrete"),
    (820, "Limestone"),
    (832, "Granite"),
    (836, "Pavement"),
    (848, "Brick"),
    (864, "Pebble"),
    (880, "Cobblestone"),
    (896, "Rock"),
    (912, "Sandstone"),
    (1040, "CorrodedMetal"),
    (1056, "DiamondPlate"),
    (1072, "Foil"),
    (1088, "Metal"),
    (1280, "Grass"),
    (1284, "LeafyGrass"),
    (1296, "Sand"),
    (1312, "Fabric"),
    (1328, "Snow"),
    (1344, "Mud"),
    (1360, "Ground"),
    (1376, "Asphalt"),
    (1392, "Salt"),
    (1536, "Ice"),
    (1552, "Glacier"),
    (1568, "Glass"),
    (1584, "ForceField"),
    (2304, "Cardboard"),
    (2305, "Carpet"),
    (2306, "CeramicTiles"),
    (2307, "ClayRoofTiles"),
    (2308, "RoofShingles"),
    (2309, "Leather"),
    (2310, "Plaster"),
    (2311, "Rubber"),
];

/// `CameraType` enum (u32).
const CAMERA_TYPE_NAMES: &[(u64, &str)] = &[
    (0, "Fixed"),
    (1, "Attach"),
    (2, "Watch"),
    (3, "Track"),
    (4, "Follow"),
    (5, "Custom"),
    (6, "Scriptable"),
    (7, "Orbital"),
];

/// Read and decode the value at a resolved address.
fn read_value<R: MemReader>(
    mem: &R,
    offsets: &Offsets,
    spec: &ValueSpec,
    addr: u64,
) -> Result<Value> {
    Ok(match spec {
        ValueSpec::Float32 => Value::from(f32_at(mem, addr)? as f64),
        ValueSpec::Float64 => Value::from(f64_at(mem, addr)?),
        ValueSpec::Int64 => Value::from(i64_at(mem, addr)?),
        ValueSpec::UInt64 => Value::from(mem.read_u64(addr)?),
        ValueSpec::BoolByte => Value::Bool(u8_at(mem, addr)? != 0),
        ValueSpec::AnchoredBit => Value::Bool((mem.read_u64(addr)? & 0x20) == 0),
        ValueSpec::CanCollideBit => Value::Bool((u8_at(mem, addr)? & 0x02) != 0),
        ValueSpec::Color3U8 => {
            let bytes = read_array::<3, _>(mem, addr)?;
            color3_json(bytes[0], bytes[1], bytes[2])
        }
        ValueSpec::Color3F32 => {
            let bytes = read_array::<12, _>(mem, addr)?;
            color3_json_f32(
                f32_from_slice(&bytes, 0),
                f32_from_slice(&bytes, 4),
                f32_from_slice(&bytes, 8),
            )
        }
        ValueSpec::Vector2F32 => vector2_json(mem, addr)?,
        ValueSpec::Vector3F32 => vector3_json(mem, addr)?,
        ValueSpec::CFrame => cframe_json(mem, addr, false)?,
        ValueSpec::CFrameRotationOnly => cframe_json(mem, addr, true)?,
        ValueSpec::FieldOfView => {
            // Stored in radians; Roblox reports degrees.
            Value::from(f32_at(mem, addr)?.to_degrees() as f64)
        }
        ValueSpec::Material => enum_value(u16_at(mem, addr)? as u64, MATERIAL_NAMES),
        ValueSpec::CameraType => enum_value(u32_at(mem, addr)? as u64, CAMERA_TYPE_NAMES),
        ValueSpec::InstanceRef => {
            // The slot holds the referenced instance's pointer; a null slot
            // is a null reference (instance_ref_json handles it).
            let target = mem.read_u64(addr)?;
            instance_ref_json(mem, offsets, target)?
        }
        ValueSpec::StringSso => Value::String(mem.read_string(addr)?),
    })
}

fn color3_json(r: u8, g: u8, b: u8) -> Value {
    json!({
        "r": f64::from(r) / 255.0,
        "g": f64::from(g) / 255.0,
        "b": f64::from(b) / 255.0,
    })
}

fn color3_json_f32(r: f32, g: f32, b: f32) -> Value {
    json!({
        "r": f64::from(r),
        "g": f64::from(g),
        "b": f64::from(b),
    })
}

fn f32_from_slice(buf: &[u8], offset: usize) -> f32 {
    f32::from_le_bytes(buf[offset..offset + 4].try_into().expect("4-byte slice"))
}

fn vector2_json<R: MemReader>(mem: &R, addr: u64) -> Result<Value> {
    let buf = read_array::<8, _>(mem, addr)?;
    Ok(json!({
        "x": f64::from(f32_from_slice(&buf, 0)),
        "y": f64::from(f32_from_slice(&buf, 4)),
    }))
}

fn vector3_json<R: MemReader>(mem: &R, addr: u64) -> Result<Value> {
    let buf = read_array::<12, _>(mem, addr)?;
    Ok(json!({
        "x": f64::from(f32_from_slice(&buf, 0)),
        "y": f64::from(f32_from_slice(&buf, 4)),
        "z": f64::from(f32_from_slice(&buf, 8)),
    }))
}

/// CFrame layout (verified live 2026-12-28): 36 bytes of rotation (9×f32,
/// memory order — row/col convention settles at M2 projection) followed by
/// position 3×f32 at `+0x24`. Read in a single syscall to avoid torn reads
/// on moving cameras/parts. `rotation_only` zeroes the position
/// (`BasePart.Rotation` semantics).
fn cframe_json<R: MemReader>(mem: &R, addr: u64, rotation_only: bool) -> Result<Value> {
    let (m, position) = if rotation_only {
        let buf = read_array::<36, _>(mem, addr)?;
        let m = std::array::from_fn::<f32, 9, _>(|i| f32_from_slice(&buf, i * 4));
        (m, json!({ "x": 0.0, "y": 0.0, "z": 0.0 }))
    } else {
        let buf = read_array::<48, _>(mem, addr)?;
        let m = std::array::from_fn::<f32, 9, _>(|i| f32_from_slice(&buf, i * 4));
        let pos = json!({
            "x": f64::from(f32_from_slice(&buf, 36)),
            "y": f64::from(f32_from_slice(&buf, 40)),
            "z": f64::from(f32_from_slice(&buf, 44)),
        });
        (m, pos)
    };
    Ok(json!({
        "position": position,
        "rotation": {
            "m11": f64::from(m[0]), "m12": f64::from(m[1]), "m13": f64::from(m[2]),
            "m21": f64::from(m[3]), "m22": f64::from(m[4]), "m23": f64::from(m[5]),
            "m31": f64::from(m[6]), "m32": f64::from(m[7]), "m33": f64::from(m[8]),
        },
    }))
}

/// Known enum member → `{"name", "value"}`; unknown → bare number.
fn enum_value(raw: u64, table: &[(u64, &str)]) -> Value {
    match table.iter().find(|(value, _)| *value == raw) {
        Some((_, name)) => json!({ "name": name, "value": raw }),
        None => Value::from(raw),
    }
}

/// Instance reference: `{path, class}` via the parent chain, or null.
/// A stale or unreadable reference decodes to null — never a guess.
fn instance_ref_json<R: MemReader>(mem: &R, offsets: &Offsets, addr: u64) -> Result<Value> {
    if addr < MIN_VALID_PTR {
        return Ok(Value::Null);
    }
    let Ok(class) = datamodel::read_class(mem, offsets, addr) else {
        return Ok(Value::Null);
    };
    let path = instance_path(mem, offsets, addr)?;
    Ok(json!({ "path": path, "class": class }))
}

/// `Instance.Parent` decoded (null when the parent pointer is null).
fn read_parent_ref<R: MemReader>(mem: &R, offsets: &Offsets, addr: u64) -> Result<Value> {
    let Some(parent_offset) = offsets.parent else {
        return Ok(Value::Null);
    };
    let parent = mem.read_u64(addr + parent_offset)?;
    instance_ref_json(mem, offsets, parent)
}

/// Dot-path of `addr` from the DataModel root (root itself is `""`, matching
/// the tree schema §5.1). Walks the parent chain with a cycle guard; the root
/// contributes no name.
fn instance_path<R: MemReader>(mem: &R, offsets: &Offsets, addr: u64) -> Result<String> {
    if datamodel::read_class(mem, offsets, addr)? == "DataModel" {
        return Ok(String::new());
    }
    let mut names = vec![datamodel::read_name(mem, offsets, addr)?];
    let Some(parent_offset) = offsets.parent else {
        // No parent offset: cannot walk the chain — degrade to name-only.
        return Ok(names.join("."));
    };
    let mut current = addr;
    for _ in 0..MAX_PARENT_WALK {
        // Best-effort walk: a stale parent slot truncates the chain instead
        // of failing the whole read (live: camera resets leave freed
        // pointers in parent slots — reading them fails at the slot +0x18).
        let Ok(parent) = mem.read_u64(current + parent_offset) else {
            break;
        };
        if parent < MIN_VALID_PTR {
            break;
        }
        let Ok(class) = datamodel::read_class(mem, offsets, parent) else {
            break;
        };
        if class == "DataModel" {
            break; // chain reached the root — the root contributes no name
        }
        let Ok(name) = datamodel::read_name(mem, offsets, parent) else {
            break;
        };
        names.push(name);
        current = parent;
    }
    names.reverse();
    Ok(names.join("."))
}

/// Resolve a property offset to an absolute address. `Via` anchors are read
/// as pointers on the same instance; a null anchor resolves to `None`
/// (→ value null, never a guess).
fn resolve_address<R: MemReader>(
    mem: &R,
    offsets: &Offsets,
    instance: u64,
    class: &str,
    prop: &PropertyOffset,
    depth: usize,
) -> Result<Option<u64>> {
    match prop {
        PropertyOffset::Direct(offset) => Ok(Some(instance + offset)),
        PropertyOffset::Via { offset, via } => {
            if depth >= MAX_VIA_DEPTH {
                return Err(Error::Other(format!(
                    "via chain too deep at '{class}.{via}' — offset file bug?"
                )));
            }
            let via_prop = offsets.property(class, via).ok_or_else(|| {
                Error::Other(format!(
                    "via anchor '{via}' has no offset on class '{class}'"
                ))
            })?;
            // The via anchor is a pointer property on the same instance:
            // resolve it to its slot, then dereference to the subobject base.
            let Some(via_slot) =
                resolve_address(mem, offsets, instance, class, via_prop, depth + 1)?
            else {
                return Ok(None);
            };
            let subobject = mem.read_u64(via_slot)?;
            if subobject < MIN_VALID_PTR {
                // Null subobject (e.g. a part without a Primitive) — the value
                // is null, never a guess.
                return Ok(None);
            }
            Ok(Some(subobject + offset))
        }
    }
}

// ---- byte reads (built on MemReader::read_bytes; no unsafe outside memory/) ----

fn read_array<const N: usize, R: MemReader>(mem: &R, addr: u64) -> Result<[u8; N]> {
    let mut buf = [0u8; N];
    mem.read_bytes(addr, &mut buf)?;
    Ok(buf)
}

fn u8_at<R: MemReader>(mem: &R, addr: u64) -> Result<u8> {
    Ok(read_array::<1, _>(mem, addr)?[0])
}

fn u16_at<R: MemReader>(mem: &R, addr: u64) -> Result<u16> {
    Ok(u16::from_le_bytes(read_array::<2, _>(mem, addr)?))
}

fn u32_at<R: MemReader>(mem: &R, addr: u64) -> Result<u32> {
    Ok(u32::from_le_bytes(read_array::<4, _>(mem, addr)?))
}

fn i64_at<R: MemReader>(mem: &R, addr: u64) -> Result<i64> {
    Ok(i64::from_le_bytes(read_array::<8, _>(mem, addr)?))
}

fn f32_at<R: MemReader>(mem: &R, addr: u64) -> Result<f32> {
    Ok(f32::from_le_bytes(read_array::<4, _>(mem, addr)?))
}

fn f64_at<R: MemReader>(mem: &R, addr: u64) -> Result<f64> {
    Ok(f64::from_le_bytes(read_array::<8, _>(mem, addr)?))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::offsets::{ClassProperties, Offsets, PropertiesSection};
    use std::collections::BTreeMap;

    /// In-process [`MemReader`] over non-overlapping memory regions — lets
    /// the decoders be unit-tested without a live game (docs §3.2).
    #[derive(Default)]
    struct MockMem {
        regions: BTreeMap<u64, Vec<u8>>,
    }

    impl MockMem {
        /// Allocate a zero-filled region at `addr`.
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
            let offset = (addr - *start) as usize;
            region[offset..offset + bytes.len()].copy_from_slice(bytes);
        }

        fn set_u8(&mut self, addr: u64, v: u8) {
            self.put(addr, &[v]);
        }
        fn set_u16(&mut self, addr: u64, v: u16) {
            self.put(addr, &v.to_le_bytes());
        }
        fn set_u32(&mut self, addr: u64, v: u32) {
            self.put(addr, &v.to_le_bytes());
        }
        fn set_u64(&mut self, addr: u64, v: u64) {
            self.put(addr, &v.to_le_bytes());
        }
        fn set_i64(&mut self, addr: u64, v: i64) {
            self.put(addr, &v.to_le_bytes());
        }
        fn set_f32(&mut self, addr: u64, v: f32) {
            self.put(addr, &v.to_le_bytes());
        }
        fn set_f64(&mut self, addr: u64, v: f64) {
            self.put(addr, &v.to_le_bytes());
        }

        /// Write an inline SSO string (length < 0x10) at `addr`.
        fn set_sso(&mut self, addr: u64, s: &str) {
            let mut buf = [0u8; 0x20];
            buf[..s.len()].copy_from_slice(s.as_bytes());
            buf[0x10..0x18].copy_from_slice(&(s.len() as u64).to_le_bytes());
            self.put(addr, &buf);
        }

        fn bytes(&self, addr: u64, len: usize) -> Result<&[u8]> {
            let (start, region) = self
                .regions
                .range(..=addr)
                .next_back()
                .ok_or(Error::ReadFailed { addr })?;
            let offset = (addr - *start) as usize;
            if offset + len > region.len() {
                return Err(Error::ReadFailed { addr });
            }
            Ok(&region[offset..offset + len])
        }
    }

    impl MemReader for MockMem {
        fn read_bytes(&self, addr: u64, buf: &mut [u8]) -> Result<()> {
            if buf.is_empty() {
                return Ok(());
            }
            buf.copy_from_slice(self.bytes(addr, buf.len())?);
            Ok(())
        }
    }

    fn test_offsets() -> Offsets {
        let mut properties: PropertiesSection = BTreeMap::new();
        let mut base_part: ClassProperties = BTreeMap::new();
        base_part.insert("Transparency".into(), PropertyOffset::Direct(0x118));
        base_part.insert("Color".into(), PropertyOffset::Direct(0x11C));
        base_part.insert("Primitive".into(), PropertyOffset::Direct(0x178));
        base_part.insert(
            "Anchored".into(),
            PropertyOffset::Via {
                offset: 0x1B0,
                via: "Primitive".into(),
            },
        );
        base_part.insert(
            "CanCollide".into(),
            PropertyOffset::Via {
                offset: 0x1BE,
                via: "Primitive".into(),
            },
        );
        base_part.insert(
            "Material".into(),
            PropertyOffset::Via {
                offset: 0x256,
                via: "Primitive".into(),
            },
        );
        base_part.insert(
            "CFrame".into(),
            PropertyOffset::Via {
                offset: 0xB0,
                via: "Primitive".into(),
            },
        );
        base_part.insert(
            "Rotation".into(),
            PropertyOffset::Via {
                offset: 0xB0,
                via: "Primitive".into(),
            },
        );
        base_part.insert(
            "Position".into(),
            PropertyOffset::Via {
                offset: 0xD4,
                via: "Primitive".into(),
            },
        );
        properties.insert("BasePart".into(), base_part);
        let mut player: ClassProperties = BTreeMap::new();
        player.insert("UserId".into(), PropertyOffset::Direct(0xB8));
        player.insert("Team".into(), PropertyOffset::Direct(0x310));
        properties.insert("Player".into(), player);
        let mut workspace: ClassProperties = BTreeMap::new();
        workspace.insert("CurrentCamera".into(), PropertyOffset::Direct(0x4D0));
        properties.insert("Workspace".into(), workspace);
        let mut camera: ClassProperties = BTreeMap::new();
        camera.insert("FieldOfView".into(), PropertyOffset::Direct(0x128));
        properties.insert("Camera".into(), camera);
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

    /// A tiny mock world: DataModel → Workspace → "Baseplate" (MeshPart with
    /// a Primitive) plus a Team instance under Workspace, and a Camera
    /// referenced by the `Workspace.CurrentCamera` *property* (not a child).
    struct Fixture {
        mem: MockMem,
        offsets: Offsets,
        data_model: u64,
        part: u64,
        prim: u64,
        team: u64,
        camera: u64,
    }

    fn fixture() -> Fixture {
        const DM: u64 = 0x10_0000;
        const WS: u64 = 0x20_0000;
        const PART: u64 = 0x30_0000;
        const PRIM: u64 = 0x40_0000;
        const TEAM: u64 = 0x50_0000;
        const CAM: u64 = 0x60_0000;

        let mut mem = MockMem::default();
        mem.alloc(DM, 0x600)
            .alloc(WS, 0x600)
            .alloc(PART, 0x600)
            .alloc(PRIM, 0x600)
            .alloc(TEAM, 0x600)
            .alloc(CAM, 0x600)
            .alloc(0x70_0000, 0x20_000) // SSO strings (names + classes)
            .alloc(0x80_0000, 0x50_000) // class descriptors
            .alloc(0x90_0000, 0x40_000); // children containers + arrays

        // DataModel root.
        mem.set_u64(DM + 0x18, 0x80_0000);
        mem.set_u64(0x80_0008, 0x71_0000);
        mem.set_sso(0x71_0000, "DataModel");
        mem.set_u64(DM + 0x60, 0);
        mem.set_u64(DM + 0x68, 0x70_0000);
        mem.set_sso(0x70_0000, "DataModel");
        mem.set_u64(DM + 0x70, 0x90_0000);
        mem.set_u64(0x90_0000, 0x91_0000);
        mem.set_u64(0x90_0008, 0x91_0010);
        mem.set_u64(0x91_0000, WS);
        mem.set_u64(0x91_0008, 1);

        // Workspace.
        mem.set_u64(WS + 0x18, 0x81_0000);
        mem.set_u64(0x81_0008, 0x71_0100);
        mem.set_sso(0x71_0100, "Workspace");
        mem.set_u64(WS + 0x60, DM);
        mem.set_u64(WS + 0x68, 0x70_0100);
        mem.set_sso(0x70_0100, "Workspace");
        mem.set_u64(WS + 0x70, 0x92_0000);
        mem.set_u64(0x92_0000, 0x93_0000);
        mem.set_u64(0x92_0008, 0x93_0010);
        mem.set_u64(0x93_0000, PART);
        mem.set_u64(0x93_0008, 1);

        // "Baseplate" — a MeshPart (BasePart subclass) with a Primitive.
        mem.set_u64(PART + 0x18, 0x82_0000);
        mem.set_u64(0x82_0008, 0x71_0200);
        mem.set_sso(0x71_0200, "MeshPart");
        mem.set_u64(PART + 0x60, WS);
        mem.set_u64(PART + 0x68, 0x70_0200);
        mem.set_sso(0x70_0200, "Baseplate");
        mem.set_u64(PART + 0x70, 0); // no children
        mem.set_f32(PART + 0x118, 0.5);
        mem.set_u8(PART + 0x11C, 255);
        mem.set_u8(PART + 0x11D, 128);
        mem.set_u8(PART + 0x11E, 0);
        mem.set_u64(PART + 0x178, PRIM);
        mem.set_u64(PRIM + 0x1B0, 0x20); // anchored flag bit set → not anchored
        mem.set_u16(PRIM + 0x256, 256); // Plastic
        mem.set_f32(PRIM + 0xB0, 1.0); // m11
        mem.set_f32(PRIM + 0xC0, 1.0); // m22
        mem.set_f32(PRIM + 0xD0, 1.0); // m33
        mem.set_f32(PRIM + 0xD4, 10.0); // position x
        mem.set_f32(PRIM + 0xD8, 20.0);
        mem.set_f32(PRIM + 0xDC, 30.0);
        mem.set_f32(PRIM + 0x1C4, 4.0); // size
        mem.set_f32(PRIM + 0x1C8, 5.0);
        mem.set_f32(PRIM + 0x1CC, 6.0);

        // Team instance under Workspace.
        mem.set_u64(TEAM + 0x18, 0x83_0000);
        mem.set_u64(0x83_0008, 0x71_0300);
        mem.set_sso(0x71_0300, "Team");
        mem.set_u64(TEAM + 0x60, WS);
        mem.set_u64(TEAM + 0x68, 0x70_0300);
        mem.set_sso(0x70_0300, "RedTeam");
        mem.set_u64(TEAM + 0x70, 0);

        // Camera — referenced by the Workspace.CurrentCamera property, not a
        // child (matches the live tree).
        mem.set_u64(CAM + 0x18, 0x84_0000);
        mem.set_u64(0x84_0008, 0x71_0400);
        mem.set_sso(0x71_0400, "Camera");
        mem.set_u64(CAM + 0x60, WS);
        mem.set_u64(CAM + 0x68, 0x70_0400);
        mem.set_sso(0x70_0400, "Camera");
        mem.set_u64(CAM + 0x70, 0);
        mem.set_f32(CAM + 0x128, 1.0); // FieldOfView in radians
        mem.set_u64(WS + 0x4D0, CAM);

        Fixture {
            mem,
            offsets: test_offsets(),
            data_model: DM,
            part: PART,
            prim: PRIM,
            team: TEAM,
            camera: CAM,
        }
    }

    fn supported_value(result: GetResult) -> (String, Value) {
        match result {
            GetResult::Supported { r#type, value, .. } => (r#type, value),
            other => panic!("expected Supported, got {other:?}"),
        }
    }

    #[test]
    fn end_to_end_get_decodes_supported_properties() {
        let fx = fixture();
        let mem = &fx.mem;
        let dm = fx.data_model;

        // f32 property through the resolved path.
        let result = get(mem, &fx.offsets, dm, "Workspace.Baseplate", "Transparency").unwrap();
        let (r#type, value) = supported_value(result);
        assert_eq!(r#type, "float");
        assert!((value.as_f64().unwrap() - 0.5).abs() < 1e-6);

        // Instance-chain properties.
        let result = get(mem, &fx.offsets, dm, "Workspace.Baseplate", "Name").unwrap();
        let (r#type, value) = supported_value(result);
        assert_eq!(r#type, "string");
        assert_eq!(value.as_str().unwrap(), "Baseplate");

        let result = get(mem, &fx.offsets, dm, "Workspace.Baseplate", "ClassName").unwrap();
        let (_, value) = supported_value(result);
        assert_eq!(value.as_str().unwrap(), "MeshPart");

        // Root instance (empty path).
        let result = get(mem, &fx.offsets, dm, "", "ClassName").unwrap();
        let (_, value) = supported_value(result);
        assert_eq!(value.as_str().unwrap(), "DataModel");

        // Parent → instance reference with path + class.
        let result = get(mem, &fx.offsets, dm, "Workspace.Baseplate", "Parent").unwrap();
        let (r#type, value) = supported_value(result);
        assert_eq!(r#type, "Instance");
        assert_eq!(value["path"].as_str().unwrap(), "Workspace");
        assert_eq!(value["class"].as_str().unwrap(), "Workspace");
    }

    #[test]
    fn property_chain_walks_instance_references() {
        let fx = fixture();
        let mem = &fx.mem;
        let dm = fx.data_model;

        // `Workspace.CurrentCamera` is a property, not a child: the trailing
        // segment drops into the property chain and the camera's FieldOfView
        // (stored in radians) decodes through it.
        let result = get(
            mem,
            &fx.offsets,
            dm,
            "Workspace.CurrentCamera",
            "FieldOfView",
        )
        .unwrap();
        match result {
            GetResult::Supported {
                path,
                property,
                r#type,
                value,
                ..
            } => {
                assert_eq!(path, "Workspace.CurrentCamera");
                assert_eq!(property, "FieldOfView");
                assert_eq!(r#type, "float");
                let expected = 1.0f64.to_degrees();
                assert!((value.as_f64().unwrap() - expected).abs() < 1e-3);
            }
            other => panic!("expected Supported, got {other:?}"),
        }

        // The same chain written directly into the property argument.
        let result = get(
            mem,
            &fx.offsets,
            dm,
            "Workspace",
            "CurrentCamera.FieldOfView",
        )
        .unwrap();
        match result {
            GetResult::Supported { path, property, .. } => {
                assert_eq!(path, "Workspace.CurrentCamera");
                assert_eq!(property, "FieldOfView");
            }
            other => panic!("expected Supported, got {other:?}"),
        }

        // A bare instance reference decodes to {path, class}.
        let result = get(mem, &fx.offsets, dm, "Workspace", "CurrentCamera").unwrap();
        let (r#type, value) = supported_value(result);
        assert_eq!(r#type, "Instance");
        assert_eq!(value["path"].as_str().unwrap(), "Workspace.Camera");
        assert_eq!(value["class"].as_str().unwrap(), "Camera");
    }

    #[test]
    fn stale_parent_slot_truncates_reference_path() {
        let mut fx = fixture();
        // A freed pointer in the parent slot must truncate the path, not fail
        // the read (live: camera resets leave garbage behind — reading the
        // slot fails at parent + class-descriptor offset).
        fx.mem.set_u64(fx.camera + 0x60, 0xdead_beef_c0de_0000);
        let result = get(
            &fx.mem,
            &fx.offsets,
            fx.data_model,
            "Workspace",
            "CurrentCamera",
        )
        .unwrap();
        let (_, value) = supported_value(result);
        assert_eq!(value["path"].as_str().unwrap(), "Camera");
        assert_eq!(value["class"].as_str().unwrap(), "Camera");
    }

    #[test]
    fn base_part_hierarchy_resolves_for_subclasses() {
        let fx = fixture();
        // The instance is a MeshPart; only BasePart offsets exist.
        let result = get(
            &fx.mem,
            &fx.offsets,
            fx.data_model,
            "Workspace.Baseplate",
            "Color",
        )
        .unwrap();
        let (r#type, value) = supported_value(result);
        assert_eq!(r#type, "Color3");
        assert!((value["r"].as_f64().unwrap() - 1.0).abs() < 1e-9);
        assert!((value["g"].as_f64().unwrap() - 128.0 / 255.0).abs() < 1e-9);
        assert_eq!(value["b"].as_f64().unwrap(), 0.0);
    }

    #[test]
    fn anchored_bit_is_inverted() {
        let mut fx = fixture();
        // Flag bit set (0x20) → anchored == false.
        let result = get(
            &fx.mem,
            &fx.offsets,
            fx.data_model,
            "Workspace.Baseplate",
            "Anchored",
        )
        .unwrap();
        let (_, value) = supported_value(result);
        assert!(!value.as_bool().unwrap());
        // Bit clear → anchored == true.
        fx.mem.set_u64(fx.prim + 0x1B0, 0x00);
        let result = get(
            &fx.mem,
            &fx.offsets,
            fx.data_model,
            "Workspace.Baseplate",
            "Anchored",
        )
        .unwrap();
        let (_, value) = supported_value(result);
        assert!(value.as_bool().unwrap());
    }

    #[test]
    fn can_collide_bit_decodes_both_states() {
        let mut fx = fixture();
        // Bit 1 clear → CanCollide == false.
        fx.mem.set_u8(fx.prim + 0x1BE, 0x3D);
        let result = get(
            &fx.mem,
            &fx.offsets,
            fx.data_model,
            "Workspace.Baseplate",
            "CanCollide",
        )
        .unwrap();
        let (ty, value) = supported_value(result);
        assert_eq!(ty, "bool");
        assert!(!value.as_bool().unwrap());

        // Bit 1 set → CanCollide == true.
        fx.mem.set_u8(fx.prim + 0x1BE, 0x3F);
        let result = get(
            &fx.mem,
            &fx.offsets,
            fx.data_model,
            "Workspace.Baseplate",
            "CanCollide",
        )
        .unwrap();
        let (_, value) = supported_value(result);
        assert!(value.as_bool().unwrap());
    }

    #[test]
    fn material_enum_known_and_unknown() {
        let mut fx = fixture();
        let result = get(
            &fx.mem,
            &fx.offsets,
            fx.data_model,
            "Workspace.Baseplate",
            "Material",
        )
        .unwrap();
        let (r#type, value) = supported_value(result);
        assert_eq!(r#type, "Material");
        assert_eq!(value["name"].as_str().unwrap(), "Plastic");
        assert_eq!(value["value"].as_u64().unwrap(), 256);

        // Unknown member → bare number (never guessed).
        fx.mem.set_u16(fx.prim + 0x256, 12_345);
        let result = get(
            &fx.mem,
            &fx.offsets,
            fx.data_model,
            "Workspace.Baseplate",
            "Material",
        )
        .unwrap();
        let (_, value) = supported_value(result);
        assert_eq!(value.as_u64().unwrap(), 12_345);
    }

    #[test]
    fn cframe_layout_and_rotation_zeroes_position() {
        let fx = fixture();
        let result = get(
            &fx.mem,
            &fx.offsets,
            fx.data_model,
            "Workspace.Baseplate",
            "CFrame",
        )
        .unwrap();
        let (r#type, value) = supported_value(result);
        assert_eq!(r#type, "CFrame");
        assert_eq!(value["rotation"]["m11"].as_f64().unwrap(), 1.0);
        assert_eq!(value["rotation"]["m22"].as_f64().unwrap(), 1.0);
        assert_eq!(value["rotation"]["m33"].as_f64().unwrap(), 1.0);
        assert_eq!(value["position"]["x"].as_f64().unwrap(), 10.0);
        assert_eq!(value["position"]["y"].as_f64().unwrap(), 20.0);
        assert_eq!(value["position"]["z"].as_f64().unwrap(), 30.0);

        let result = get(
            &fx.mem,
            &fx.offsets,
            fx.data_model,
            "Workspace.Baseplate",
            "Rotation",
        )
        .unwrap();
        let (r#type, value) = supported_value(result);
        assert_eq!(r#type, "CFrame");
        assert_eq!(value["rotation"]["m11"].as_f64().unwrap(), 1.0);
        assert_eq!(value["position"]["x"].as_f64().unwrap(), 0.0);
    }

    #[test]
    fn null_via_subobject_yields_null_value() {
        let mut fx = fixture();
        fx.mem.set_u64(fx.part + 0x178, 0); // Primitive = null
        let result = get(
            &fx.mem,
            &fx.offsets,
            fx.data_model,
            "Workspace.Baseplate",
            "Position",
        )
        .unwrap();
        let (r#type, value) = supported_value(result);
        assert_eq!(r#type, "Vector3");
        assert!(value.is_null());
    }

    #[test]
    fn unsupported_properties_report_exactly_three_keys() {
        let fx = fixture();
        // Archivable has no offset in the file.
        let result = get(
            &fx.mem,
            &fx.offsets,
            fx.data_model,
            "Workspace.Baseplate",
            "Archivable",
        )
        .unwrap();
        assert!(matches!(result, GetResult::Unsupported { .. }));
        // Via anchors requested directly have no type → unsupported.
        let result = get(
            &fx.mem,
            &fx.offsets,
            fx.data_model,
            "Workspace.Baseplate",
            "Primitive",
        )
        .unwrap();
        assert!(matches!(result, GetResult::Unsupported { .. }));

        // JSON shape is exactly {"supported","class","property"}.
        let json = serde_json::to_string(&GetResult::unsupported("Humanoid", "Team")).unwrap();
        assert_eq!(
            json,
            r#"{"supported":false,"class":"Humanoid","property":"Team"}"#
        );
    }

    #[test]
    fn value_spec_table_matches_class() {
        assert!(matches!(
            value_spec("IntValue", "Value"),
            Some(ValueSpec::Int64)
        ));
        assert!(matches!(
            value_spec("NumberValue", "Value"),
            Some(ValueSpec::Float64)
        ));
        assert!(matches!(
            value_spec("BoolValue", "Value"),
            Some(ValueSpec::BoolByte)
        ));
        assert!(matches!(
            value_spec("StringValue", "Value"),
            Some(ValueSpec::StringSso)
        ));
        assert!(matches!(
            value_spec("Color3Value", "Value"),
            Some(ValueSpec::Color3F32)
        ));
        assert!(matches!(
            value_spec("CFrameValue", "Value"),
            Some(ValueSpec::CFrame)
        ));
        assert!(matches!(
            value_spec("ObjectValue", "Value"),
            Some(ValueSpec::InstanceRef)
        ));
        assert!(matches!(
            value_spec("Seat", "Position"),
            Some(ValueSpec::Vector3F32)
        ));
        assert!(matches!(
            value_spec("Players", "LocalPlayer"),
            Some(ValueSpec::InstanceRef)
        ));
        // Unknown ValueBase subclass → no spec (→ unsupported).
        assert!(value_spec("DoubleConstrainedValue", "Value").is_none());
        // Via anchors and undecoded properties → no spec.
        assert!(value_spec("BasePart", "Primitive").is_none());
        assert!(value_spec("Workspace", "World").is_none());
        assert!(value_spec("BasePart", "Archivable").is_none());
        // Colliding property names on unrelated classes must NOT match.
        assert!(value_spec("BillboardGui", "Size").is_none());
        assert!(value_spec("BlurEffect", "Size").is_none());
        assert!(value_spec("Beam", "Transparency").is_none());
        assert!(value_spec("Beam", "Color").is_none());
        assert!(value_spec("Atmosphere", "Color").is_none());
        assert!(value_spec("AccessoryDescription", "Rotation").is_none());
    }

    #[test]
    fn colliding_property_names_on_other_classes_report_unsupported() {
        let mut fx = fixture();
        // Give the Team instance a "Size" offset in the offsets file — Team is
        // not a BasePart, so `get` must report unsupported rather than decoding
        // BasePart Vector3 bytes.
        let mut team_props = ClassProperties::new();
        team_props.insert("Size".into(), PropertyOffset::Direct(0x100));
        fx.offsets.properties.insert("Team".into(), team_props);
        let result =
            read_property(&fx.mem, &fx.offsets, "Workspace.RedTeam", fx.team, "Size").unwrap();
        assert!(matches!(
            result,
            GetResult::Unsupported {
                supported: false,
                ..
            }
        ));
    }

    #[test]
    fn gui_hierarchy_and_vector2_decode() {
        let mut mem = MockMem::default();
        mem.alloc(0x10_0000, 0x400)
            .alloc(0x70_0000, 0x1000)
            .alloc(0x80_0000, 0x1000);

        let mut offsets = test_offsets();
        let mut gui_base = ClassProperties::new();
        gui_base.insert("AbsolutePosition".into(), PropertyOffset::Direct(0xF4));
        gui_base.insert("AbsoluteSize".into(), PropertyOffset::Direct(0xFC));
        offsets.properties.insert("GuiBase2D".into(), gui_base);
        let mut gui_obj = ClassProperties::new();
        gui_obj.insert("Visible".into(), PropertyOffset::Direct(0x345));
        offsets.properties.insert("GuiObject".into(), gui_obj);
        let mut text_lbl = ClassProperties::new();
        text_lbl.insert("Text".into(), PropertyOffset::Direct(0x200));
        offsets.properties.insert("TextLabel".into(), text_lbl);

        // Set up an ImageButton instance at 0x10_0000.
        mem.set_u64(0x10_0000 + 0x18, 0x80_0000);
        mem.set_u64(0x80_0008, 0x70_0000);
        mem.set_sso(0x70_0000, "ImageButton");
        mem.set_u64(0x10_0000 + 0x68, 0x70_0040);
        mem.set_sso(0x70_0040, "IndexBTN");
        mem.set_f32(0x10_0000 + 0xF4, 22.0);
        mem.set_f32(0x10_0000 + 0xF8, 487.0);
        mem.set_f32(0x10_0000 + 0xFC, 170.0);
        mem.set_f32(0x10_0000 + 0x100, 60.0);
        mem.set_u8(0x10_0000 + 0x345, 1);

        let (ty, pos) = supported_value(
            read_property(&mem, &offsets, "IndexBTN", 0x10_0000, "AbsolutePosition").unwrap(),
        );
        assert_eq!(ty, "Vector2");
        assert_eq!(pos["x"].as_f64().unwrap(), 22.0);
        assert_eq!(pos["y"].as_f64().unwrap(), 487.0);

        let (_, size) = supported_value(
            read_property(&mem, &offsets, "IndexBTN", 0x10_0000, "AbsoluteSize").unwrap(),
        );
        assert_eq!(size["x"].as_f64().unwrap(), 170.0);
        assert_eq!(size["y"].as_f64().unwrap(), 60.0);

        let (vty, vis) = supported_value(
            read_property(&mem, &offsets, "IndexBTN", 0x10_0000, "Visible").unwrap(),
        );
        assert_eq!(vty, "bool");
        assert!(vis.as_bool().unwrap());

        // TextLabel.Text decodes as SSO string.
        mem.set_sso(0x70_0080, "TextLabel");
        mem.set_u64(0x80_0008, 0x70_0080);
        mem.set_sso(0x10_0000 + 0x200, "Index");
        let (tty, txt) =
            supported_value(read_property(&mem, &offsets, "Lbl", 0x10_0000, "Text").unwrap());
        assert_eq!(tty, "string");
        assert_eq!(txt.as_str().unwrap(), "Index");

        // Unrelated class property name collision still returns None.
        assert!(value_spec("BillboardGui", "Size").is_none());
    }

    #[test]
    fn field_of_view_converts_radians_to_degrees() {
        let mut mem = MockMem::default();
        mem.alloc(0x10_0000, 0x100);
        mem.set_f32(0x10_0000, std::f32::consts::FRAC_PI_2);
        let value = read_value(&mem, &test_offsets(), &ValueSpec::FieldOfView, 0x10_0000).unwrap();
        assert!((value.as_f64().unwrap() - 90.0).abs() < 1e-4);
    }

    #[test]
    fn instance_path_walks_the_parent_chain() {
        let fx = fixture();
        let path = instance_path(&fx.mem, &fx.offsets, fx.team).unwrap();
        assert_eq!(path, "Workspace.RedTeam");
        let reference = instance_ref_json(&fx.mem, &fx.offsets, fx.team).unwrap();
        assert_eq!(reference["path"].as_str().unwrap(), "Workspace.RedTeam");
        assert_eq!(reference["class"].as_str().unwrap(), "Team");
        // Null reference → JSON null.
        assert!(instance_ref_json(&fx.mem, &fx.offsets, 0)
            .unwrap()
            .is_null());
    }

    #[test]
    fn value_reads_decode_each_layout() {
        let mut mem = MockMem::default();
        mem.alloc(0x10_0000, 0x100);
        let offsets = test_offsets();

        mem.set_i64(0x10_0000, -42);
        let v = read_value(&mem, &offsets, &ValueSpec::Int64, 0x10_0000).unwrap();
        assert_eq!(v.as_i64().unwrap(), -42);

        mem.set_i64(0x10_0000, 5_000_000_000);
        let v = read_value(&mem, &offsets, &ValueSpec::Int64, 0x10_0000).unwrap();
        assert_eq!(v.as_i64().unwrap(), 5_000_000_000);

        mem.set_f64(0x10_0008, 1234.5);
        let v = read_value(&mem, &offsets, &ValueSpec::Float64, 0x10_0008).unwrap();
        assert_eq!(v.as_f64().unwrap(), 1234.5);

        mem.set_u8(0x10_0010, 1);
        let v = read_value(&mem, &offsets, &ValueSpec::BoolByte, 0x10_0010).unwrap();
        assert!(v.as_bool().unwrap());

        // Color3Value: 3×f32 used as-is.
        mem.set_f32(0x10_0020, 0.25);
        mem.set_f32(0x10_0024, 0.5);
        mem.set_f32(0x10_0028, 0.75);
        let v = read_value(&mem, &offsets, &ValueSpec::Color3F32, 0x10_0020).unwrap();
        assert_eq!(v["r"].as_f64().unwrap(), 0.25);
        assert_eq!(v["b"].as_f64().unwrap(), 0.75);

        // CameraType enum.
        mem.set_u32(0x10_0030, 4);
        let v = enum_value(4, CAMERA_TYPE_NAMES);
        assert_eq!(v["name"].as_str().unwrap(), "Follow");
    }
}
