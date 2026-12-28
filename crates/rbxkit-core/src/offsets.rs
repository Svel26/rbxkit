//! Offset-file loading and lookup (docs/ARCHITECTURE.md §3.4).
//!
//! **No offsets are hardcoded in Rust** — everything loads from
//! `offsets/<clientVersion>.json`. File format (hex strings, snake_case):
//!
//! ```json
//! {
//!   "clientVersion": "version-abc123...",
//!   "source": "https://www.rbxoffsets.com/",
//!   "retrievedAt": "2026-12-28",
//!   "instance": { "children_container": "0x70", "name": "0x68",
//!                 "name_field": "0x0", "class_descriptor": "0x18",
//!                 "class_name_field": "0x8" },
//!   "datamodel": { "...": "..." }
//! }
//! ```
//!
//! Lookup order for a client version:
//! 1. `--offsets <dir>` (CLI flag)
//! 2. `$RBXKIT_OFFSETS_DIR`
//! 3. `./offsets` (relative to the working directory)
//! 4. `<exe dir>/offsets` and `<exe dir>/../offsets` (repo checkout layout)

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

use serde::de::Error as _;
use serde::ser::SerializeMap;
use serde::{Deserialize, Deserializer, Serialize, Serializer};

use crate::error::{Error, Result};

/// Serialize a u64 offset as `"0x70"`-style hex (uppercase digits, the
/// convention the committed offsets files use).
fn hex_serialize<S>(value: &u64, serializer: S) -> std::result::Result<S::Ok, S::Error>
where
    S: Serializer,
{
    serializer.serialize_str(&format!("0x{value:X}"))
}

fn opt_hex_serialize<S>(value: &Option<u64>, serializer: S) -> std::result::Result<S::Ok, S::Error>
where
    S: Serializer,
{
    match value {
        Some(value) => hex_serialize(value, serializer),
        None => serializer.serialize_none(),
    }
}

/// Where a property's bytes live, relative to an instance.
///
/// - [`PropertyOffset::Direct`] — the offset is instance-relative; read at
///   `instance_addr + offset`.
/// - [`PropertyOffset::Via`] — the offset is relative to a subobject reached by
///   dereferencing another property on the same instance (`via`). E.g.
///   `BasePart.Position` is `Via { offset: 0xD4, via: "Primitive" }`: read the
///   pointer at `instance + <BasePart.Primitive>`, then read at `subobject +
///   0xD4`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PropertyOffset {
    Direct(u64),
    Via { offset: u64, via: String },
}

impl<'de> Deserialize<'de> for PropertyOffset {
    fn deserialize<D>(deserializer: D) -> std::result::Result<Self, D::Error>
    where
        D: Deserializer<'de>,
    {
        let value = serde_json::Value::deserialize(deserializer)?;
        match &value {
            serde_json::Value::Object(map) => {
                let offset = map
                    .get("offset")
                    .and_then(parse_offset_value)
                    .ok_or_else(|| D::Error::custom("via-property requires an 'offset'"))?;
                let via = map
                    .get("via")
                    .and_then(|v| v.as_str())
                    .ok_or_else(|| D::Error::custom("via-property requires a 'via'"))?;
                Ok(PropertyOffset::Via {
                    offset,
                    via: via.to_string(),
                })
            }
            other => parse_offset_value(other)
                .map(PropertyOffset::Direct)
                .ok_or_else(|| D::Error::custom(format!("bad property offset: {other}"))),
        }
    }
}

impl Serialize for PropertyOffset {
    fn serialize<S>(&self, serializer: S) -> std::result::Result<S::Ok, S::Error>
    where
        S: Serializer,
    {
        match self {
            PropertyOffset::Direct(offset) => hex_serialize(offset, serializer),
            PropertyOffset::Via { offset, via } => {
                let mut map = serializer.serialize_map(Some(2))?;
                map.serialize_entry("offset", &format!("0x{offset:X}"))?;
                map.serialize_entry("via", via)?;
                map.end()
            }
        }
    }
}

/// `ClassName -> PropertyName -> PropertyOffset`.
pub type ClassProperties = BTreeMap<String, PropertyOffset>;
/// `ClassName -> ClassProperties`.
pub type PropertiesSection = BTreeMap<String, ClassProperties>;

/// Parsed `offsets/<clientVersion>.json` file (raw, with provenance).
#[derive(Debug, Clone, Deserialize, Serialize)]
pub struct OffsetFile {
    #[serde(rename = "clientVersion")]
    pub client_version: String,
    #[serde(
        default,
        skip_serializing_if = "Option::is_none",
        rename = "clientDisplayVersion"
    )]
    pub client_display_version: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub platform: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source: Option<String>,
    #[serde(
        default,
        skip_serializing_if = "Option::is_none",
        rename = "retrievedAt"
    )]
    pub retrieved_at: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub checksum: Option<String>,
    pub instance: InstanceSection,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub datamodel: Option<DataModelSection>,
    /// Verified per-class property offsets (docs/ARCHITECTURE.md §3.4).
    /// Absence of a `(class, property)` pair means the property is not
    /// decodable for this client version → report `supported: false`.
    #[serde(default)]
    pub properties: PropertiesSection,
    /// Top-level keys the typed fields above don't cover (e.g. the
    /// free-form `verifiedLive` provenance note). Preserved verbatim
    /// across `offsets update` rewrites.
    #[serde(flatten)]
    pub extra: serde_json::Map<String, serde_json::Value>,
}

#[derive(Debug, Clone, Deserialize, Serialize)]
pub struct InstanceSection {
    /// `[addr + children_container]` → container object holding
    /// `{ begin@+0x00, end@+0x08 }`; the array at `begin` is 16-byte
    /// `{ object, refcount }` slots.
    #[serde(
        rename = "children_container",
        deserialize_with = "hex_u64",
        serialize_with = "hex_serialize"
    )]
    pub children_container: u64,
    /// `[addr + name]` → name-container pointer; the SSO string is at
    /// `[container + name_field]` (default 0x0).
    #[serde(
        rename = "name",
        deserialize_with = "hex_u64",
        serialize_with = "hex_serialize"
    )]
    pub name: u64,
    /// Field offset of the SSO string inside the name container.
    #[serde(
        default = "default_zero",
        rename = "name_field",
        deserialize_with = "hex_u64",
        serialize_with = "hex_serialize"
    )]
    pub name_field: u64,
    /// `[addr + class_descriptor]` → class descriptor; `[descriptor +
    /// class_name_field]` (default 0x8) is a pointer to the SSO string
    /// object holding the class name.
    #[serde(
        rename = "class_descriptor",
        deserialize_with = "hex_u64",
        serialize_with = "hex_serialize"
    )]
    pub class_descriptor: u64,
    /// Field offset of the SSO class-name string inside the descriptor.
    #[serde(
        default = "default_eight",
        rename = "class_name_field",
        deserialize_with = "hex_u64",
        serialize_with = "hex_serialize"
    )]
    pub class_name_field: u64,
    /// `[addr + parent]` → parent instance (0 = root).
    #[serde(
        default,
        skip_serializing_if = "Option::is_none",
        rename = "parent",
        deserialize_with = "opt_hex_u64",
        serialize_with = "opt_hex_serialize"
    )]
    pub parent: Option<u64>,
}

#[derive(Debug, Clone, Default, Deserialize, Serialize)]
pub struct DataModelSection {
    /// Static RVA in the module image holding a pointer to the
    /// "FakeDataModel" wrapper (reference: FedoraV3/roblox-external-sdk,
    /// lolct/RobloxMemoryAPI).
    #[serde(
        default,
        skip_serializing_if = "Option::is_none",
        rename = "fake_data_model_pointer",
        deserialize_with = "opt_hex_u64",
        serialize_with = "opt_hex_serialize"
    )]
    pub fake_data_model_pointer: Option<u64>,
    /// Offset inside FakeDataModel where the real DataModel pointer lives.
    #[serde(
        default,
        skip_serializing_if = "Option::is_none",
        rename = "fake_data_model_to_datamodel",
        deserialize_with = "opt_hex_u64",
        serialize_with = "opt_hex_serialize"
    )]
    pub fake_data_model_to_data_model: Option<u64>,
    #[serde(
        default,
        skip_serializing_if = "Option::is_none",
        rename = "creator_id",
        deserialize_with = "opt_hex_u64",
        serialize_with = "opt_hex_serialize"
    )]
    pub creator_id: Option<u64>,
    #[serde(
        default,
        skip_serializing_if = "Option::is_none",
        rename = "game_id",
        deserialize_with = "opt_hex_u64",
        serialize_with = "opt_hex_serialize"
    )]
    pub game_id: Option<u64>,
    #[serde(
        default,
        skip_serializing_if = "Option::is_none",
        rename = "place_id",
        deserialize_with = "opt_hex_u64",
        serialize_with = "opt_hex_serialize"
    )]
    pub place_id: Option<u64>,
    #[serde(
        default,
        skip_serializing_if = "Option::is_none",
        rename = "place_version",
        deserialize_with = "opt_hex_u64",
        serialize_with = "opt_hex_serialize"
    )]
    pub place_version: Option<u64>,
}

fn default_zero() -> u64 {
    0
}
fn default_eight() -> u64 {
    8
}

/// Accepts `"0x70"`, `"0X70"`, `"112"` or bare `112`.
fn hex_u64<'de, D>(deserializer: D) -> std::result::Result<u64, D::Error>
where
    D: Deserializer<'de>,
{
    let value = serde_json::Value::deserialize(deserializer)?;
    parse_offset_value(&value)
        .ok_or_else(|| D::Error::custom(format!("expected a hex/decimal offset, got {value}")))
}

fn opt_hex_u64<'de, D>(deserializer: D) -> std::result::Result<Option<u64>, D::Error>
where
    D: Deserializer<'de>,
{
    let value = serde_json::Value::deserialize(deserializer)?;
    if value.is_null() {
        return Ok(None);
    }
    parse_offset_value(&value)
        .map(Some)
        .ok_or_else(|| D::Error::custom(format!("expected a hex/decimal offset, got {value}")))
}

fn parse_offset_value(value: &serde_json::Value) -> Option<u64> {
    match value {
        serde_json::Value::String(s) => {
            let s = s.trim();
            match s
                .strip_prefix("0x")
                .or_else(|| s.strip_prefix("0X"))
                .map(|h| u64::from_str_radix(h, 16))
            {
                Some(Ok(v)) => Some(v),
                Some(Err(_)) => None,
                None => s.parse::<u64>().ok(),
            }
        }
        serde_json::Value::Number(n) => n.as_u64(),
        _ => None,
    }
}

/// Flattened, ready-to-use offsets for the memory layer.
#[derive(Debug, Clone)]
pub struct Offsets {
    pub children_container: u64,
    pub name_container: u64,
    pub name_field: u64,
    pub class_descriptor: u64,
    pub class_name_field: u64,
    pub parent: Option<u64>,
    pub fake_data_model_pointer: Option<u64>,
    pub fake_data_model_to_data_model: Option<u64>,
    pub game_id: Option<u64>,
    pub place_id: Option<u64>,
    /// Verified per-class property offsets (see [`OffsetFile::properties`]).
    pub properties: PropertiesSection,
}

impl Offsets {
    pub fn from_file(file: &OffsetFile) -> Self {
        Self {
            children_container: file.instance.children_container,
            name_container: file.instance.name,
            name_field: file.instance.name_field,
            class_descriptor: file.instance.class_descriptor,
            class_name_field: file.instance.class_name_field,
            parent: file.instance.parent,
            fake_data_model_pointer: file
                .datamodel
                .as_ref()
                .and_then(|d| d.fake_data_model_pointer),
            fake_data_model_to_data_model: file
                .datamodel
                .as_ref()
                .and_then(|d| d.fake_data_model_to_data_model),
            game_id: file.datamodel.as_ref().and_then(|d| d.game_id),
            place_id: file.datamodel.as_ref().and_then(|d| d.place_id),
            properties: file.properties.clone(),
        }
    }

    /// Exact `(class, property)` lookup. Returns `None` when the property is
    /// not present in the offsets file (→ the caller reports `supported:
    /// false`). Class-hierarchy resolution (e.g. `MeshPart` → `BasePart`) is
    /// the decoder's job; this is a raw map hit.
    pub fn property(&self, class: &str, property: &str) -> Option<&PropertyOffset> {
        self.properties.get(class)?.get(property)
    }
}

/// Load the offset file for `client_version` (see module docs for lookup
/// order). Validates that the file's `clientVersion` matches.
pub fn load(explicit_dir: Option<&Path>, client_version: &str) -> Result<OffsetFile> {
    let mut searched = String::new();
    for dir in candidate_dirs(explicit_dir) {
        let candidate = dir.join(format!("{client_version}.json"));
        if candidate.is_file() {
            let text =
                std::fs::read_to_string(&candidate).map_err(|e| Error::OffsetsMalformed {
                    path: candidate.clone(),
                    message: e.to_string(),
                })?;
            let file: OffsetFile =
                serde_json::from_str(&text).map_err(|e| Error::OffsetsMalformed {
                    path: candidate.clone(),
                    message: e.to_string(),
                })?;
            if file.client_version != client_version {
                return Err(Error::OffsetsMismatch {
                    path: candidate,
                    found: file.client_version,
                    running: client_version.to_string(),
                });
            }
            return Ok(file);
        }
        if !searched.is_empty() {
            searched.push('\n');
        }
        searched.push_str("  ");
        searched.push_str(&candidate.display().to_string());
    }
    Err(Error::OffsetsNotFound {
        version: client_version.to_string(),
        searched,
    })
}

/// Directories searched for `offsets/<clientVersion>.json`, in precedence
/// order (module docs).
fn candidate_dirs(explicit_dir: Option<&Path>) -> Vec<PathBuf> {
    let mut dirs: Vec<PathBuf> = Vec::new();
    if let Some(dir) = explicit_dir {
        dirs.push(dir.to_path_buf());
    }
    if let Ok(dir) = std::env::var("RBXKIT_OFFSETS_DIR") {
        if !dir.is_empty() {
            dirs.push(PathBuf::from(dir));
        }
    }
    dirs.push(PathBuf::from("offsets"));
    if let Ok(exe) = std::env::current_exe() {
        if let Some(dir) = exe.parent() {
            dirs.push(dir.join("offsets"));
            if let Some(parent) = dir.parent() {
                dirs.push(parent.join("offsets"));
            }
        }
    }
    dirs
}

/// Path of the first existing offset file for `client_version` (same search
/// order as [`load`]), if any. `offsets update` uses this to decide where to
/// write.
pub fn locate(explicit_dir: Option<&Path>, client_version: &str) -> Option<PathBuf> {
    candidate_dirs(explicit_dir)
        .into_iter()
        .map(|dir| dir.join(format!("{client_version}.json")))
        .find(|candidate| candidate.is_file())
}

// ---- offsets update: external dump parsing + merge ----
//
// theo (`https://offsets.imtheo.lol/<version>/offsets.json`) and rbxoffsets
// (`https://www.rbxoffsets.com/api/v1/windows/offsets/<version>/verified/offsets.json`)
// share one dump shape: a top-level `Offsets` object mapping
// `ClassName -> PropertyName -> <decimal offset>`, plus provenance headers.
// The structural `Instance` / `FakeDataModel` / `DataModel` classes carry the
// fields of the `instance` / `datamodel` sections; every other class feeds
// `properties`.

/// A parsed external offsets dump.
#[derive(Debug, Clone, Default)]
pub struct Dump {
    /// `Roblox Version` header, if present.
    pub version: Option<String>,
    /// `Source` header, if present.
    pub source: Option<String>,
    /// `Client Version` header (e.g. `0.751.0.7511605`), if present.
    pub client_display_version: Option<String>,
    /// Platform inferred from the `Client` header, if present.
    pub platform: Option<String>,
    /// Structural Instance fields from the dump's `Instance` class.
    pub instance: InstancePatch,
    /// Structural DataModel / FakeDataModel fields.
    pub datamodel: DataModelPatch,
    /// Per-class property offsets for every class other than
    /// `Instance` / `FakeDataModel` / `DataModel` (those are structural).
    pub properties: BTreeMap<String, BTreeMap<String, u64>>,
}

/// Structural Instance fields extracted from a dump (only `Some` where the
/// dump provides them — absent, never zero).
#[derive(Debug, Clone, Default)]
pub struct InstancePatch {
    pub children_container: Option<u64>,
    pub name: Option<u64>,
    pub name_field: Option<u64>,
    pub class_descriptor: Option<u64>,
    pub class_name_field: Option<u64>,
    pub parent: Option<u64>,
}

/// Structural DataModel fields extracted from a dump.
#[derive(Debug, Clone, Default)]
pub struct DataModelPatch {
    pub fake_data_model_pointer: Option<u64>,
    pub fake_data_model_to_data_model: Option<u64>,
    pub creator_id: Option<u64>,
    pub game_id: Option<u64>,
    pub place_id: Option<u64>,
    pub place_version: Option<u64>,
}

impl InstancePatch {
    fn apply(&self, section: &mut InstanceSection, changed: &mut Vec<String>) {
        apply_u64_field(
            "instance.children_container",
            self.children_container,
            section.children_container,
            &mut section.children_container,
            changed,
        );
        apply_u64_field(
            "instance.name",
            self.name,
            section.name,
            &mut section.name,
            changed,
        );
        apply_u64_field(
            "instance.name_field",
            self.name_field,
            section.name_field,
            &mut section.name_field,
            changed,
        );
        apply_u64_field(
            "instance.class_descriptor",
            self.class_descriptor,
            section.class_descriptor,
            &mut section.class_descriptor,
            changed,
        );
        apply_u64_field(
            "instance.class_name_field",
            self.class_name_field,
            section.class_name_field,
            &mut section.class_name_field,
            changed,
        );
        apply_opt_field(
            "instance.parent",
            self.parent,
            section.parent,
            &mut section.parent,
            changed,
        );
    }
}

impl DataModelPatch {
    fn apply(&self, section: &mut DataModelSection, changed: &mut Vec<String>) {
        apply_opt_field(
            "datamodel.fake_data_model_pointer",
            self.fake_data_model_pointer,
            section.fake_data_model_pointer,
            &mut section.fake_data_model_pointer,
            changed,
        );
        apply_opt_field(
            "datamodel.fake_data_model_to_datamodel",
            self.fake_data_model_to_data_model,
            section.fake_data_model_to_data_model,
            &mut section.fake_data_model_to_data_model,
            changed,
        );
        apply_opt_field(
            "datamodel.creator_id",
            self.creator_id,
            section.creator_id,
            &mut section.creator_id,
            changed,
        );
        apply_opt_field(
            "datamodel.game_id",
            self.game_id,
            section.game_id,
            &mut section.game_id,
            changed,
        );
        apply_opt_field(
            "datamodel.place_id",
            self.place_id,
            section.place_id,
            &mut section.place_id,
            changed,
        );
        apply_opt_field(
            "datamodel.place_version",
            self.place_version,
            section.place_version,
            &mut section.place_version,
            changed,
        );
    }

    pub fn is_empty(&self) -> bool {
        self.fake_data_model_pointer.is_none()
            && self.fake_data_model_to_data_model.is_none()
            && self.creator_id.is_none()
            && self.game_id.is_none()
            && self.place_id.is_none()
            && self.place_version.is_none()
    }
}

fn apply_u64_field(
    label: &str,
    patch: Option<u64>,
    current: u64,
    target: &mut u64,
    changed: &mut Vec<String>,
) {
    if let Some(new) = patch {
        if new != current {
            changed.push(format!("{label} 0x{current:X} -> 0x{new:X}"));
            *target = new;
        }
    }
}

fn apply_opt_field(
    label: &str,
    patch: Option<u64>,
    current: Option<u64>,
    target: &mut Option<u64>,
    changed: &mut Vec<String>,
) {
    if let Some(new) = patch {
        if current != Some(new) {
            match current {
                Some(old) => changed.push(format!("{label} 0x{old:X} -> 0x{new:X}")),
                None => changed.push(format!("{label} (new) 0x{new:X}")),
            }
            *target = Some(new);
        }
    }
}

/// Parse an external offsets dump (theo / rbxoffsets share the shape).
/// `label` identifies the source in error messages.
pub fn parse_dump(text: &str, label: &str) -> Result<Dump> {
    let malformed = |message: String| Error::OffsetsMalformed {
        path: label.into(),
        message,
    };
    let root: serde_json::Value =
        serde_json::from_str(text).map_err(|e| malformed(format!("not valid JSON: {e}")))?;
    let offsets = root
        .get("Offsets")
        .and_then(serde_json::Value::as_object)
        .ok_or_else(|| malformed("no \"Offsets\" object".to_string()))?;

    let header = |key: &str| {
        root.get(key)
            .and_then(serde_json::Value::as_str)
            .map(str::to_string)
    };
    let platform = header("Client").map(|client| {
        let platform = match client.contains("Windows") {
            true if client.contains("x86_64") => "windows-x64",
            true => "windows",
            false => "unknown",
        };
        platform.to_string()
    });

    let mut dump = Dump {
        version: header("Roblox Version"),
        source: header("Source"),
        client_display_version: header("Client Version"),
        platform,
        ..Dump::default()
    };

    if let Some(instance) = offsets
        .get("Instance")
        .and_then(serde_json::Value::as_object)
    {
        let num = |key: &str| instance.get(key).and_then(serde_json::Value::as_u64);
        dump.instance = InstancePatch {
            children_container: num("ChildrenStart"),
            name: num("NameContainer"),
            name_field: num("Name"),
            class_descriptor: num("ClassDescriptor"),
            class_name_field: num("ClassName"),
            parent: num("Parent"),
        };
    }
    if let Some(fake) = offsets
        .get("FakeDataModel")
        .and_then(serde_json::Value::as_object)
    {
        let num = |key: &str| fake.get(key).and_then(serde_json::Value::as_u64);
        dump.datamodel.fake_data_model_pointer = num("Pointer");
        dump.datamodel.fake_data_model_to_data_model = num("RealDataModel");
    }
    if let Some(data_model) = offsets
        .get("DataModel")
        .and_then(serde_json::Value::as_object)
    {
        let num = |key: &str| data_model.get(key).and_then(serde_json::Value::as_u64);
        dump.datamodel.creator_id = num("CreatorId");
        dump.datamodel.game_id = num("GameId");
        dump.datamodel.place_id = num("PlaceId");
        dump.datamodel.place_version = num("PlaceVersion");
    }

    for (class, props) in offsets {
        if matches!(class.as_str(), "Instance" | "FakeDataModel" | "DataModel") {
            continue;
        }
        let Some(props) = props.as_object() else {
            continue;
        };
        let entries: BTreeMap<String, u64> = props
            .iter()
            .filter_map(|(prop, value)| value.as_u64().map(|offset| (prop.clone(), offset)))
            .collect();
        if !entries.is_empty() {
            dump.properties.insert(class.clone(), entries);
        }
    }
    Ok(dump)
}

/// Outcome of merging a dump into an existing offsets file.
#[derive(Debug, Default)]
pub struct MergeReport {
    /// `(class, property)` pairs newly added from the dump, sorted.
    pub added: Vec<(String, String)>,
    /// Existing entries the dump also provides; the file's encoding
    /// (possibly a `Via` chain or a live-verified value) was preserved.
    pub kept: usize,
    /// Total `(class, property)` entries after the merge.
    pub total: usize,
    /// Instance / DataModel fields whose value changed, `"label old -> new"`.
    pub changed_fields: Vec<String>,
}

/// Merge `dump` into `file` in place.
///
/// Precedence (docs/ARCHITECTURE.md): existing `file.properties` entries are
/// **never overwritten** — they may encode decoder access patterns (`Via`
/// objects) or live-verified refinements the dump doesn't know about (the
/// dumps lack e.g. `Humanoid.Health` and `Player.Character` entirely). Dump
/// entries are added only where the file has none yet. Structural
/// instance/datamodel fields take the dump's value when present.
pub fn merge(file: &mut OffsetFile, dump: &Dump) -> MergeReport {
    let mut report = MergeReport::default();

    dump.instance
        .apply(&mut file.instance, &mut report.changed_fields);
    if file.datamodel.is_none() && !dump.datamodel.is_empty() {
        file.datamodel = Some(DataModelSection::default());
    }
    if let Some(section) = file.datamodel.as_mut() {
        dump.datamodel.apply(section, &mut report.changed_fields);
    }

    for (class, props) in &dump.properties {
        let entry = file.properties.entry(class.clone()).or_default();
        for (prop, offset) in props {
            if entry.contains_key(prop) {
                report.kept += 1;
            } else {
                entry.insert(prop.clone(), PropertyOffset::Direct(*offset));
                report.added.push((class.clone(), prop.clone()));
            }
        }
    }
    report.total = file.properties.values().map(BTreeMap::len).sum();
    report
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn offset_values_accept_hex_and_decimal() {
        let hex = serde_json::json!("0x70");
        assert_eq!(parse_offset_value(&hex), Some(0x70));
        let dec_str = serde_json::json!("112");
        assert_eq!(parse_offset_value(&dec_str), Some(112));
        let num = serde_json::json!(112);
        assert_eq!(parse_offset_value(&num), Some(112));
        assert_eq!(parse_offset_value(&serde_json::json!("garbage")), None);
        assert_eq!(parse_offset_value(&serde_json::json!(true)), None);
    }

    #[test]
    fn property_offset_accepts_direct_and_via() {
        // Direct hex string.
        let direct: PropertyOffset = serde_json::from_str("\"0x118\"").unwrap();
        assert_eq!(direct, PropertyOffset::Direct(0x118));
        // Via object.
        let via: PropertyOffset =
            serde_json::from_str("{\"offset\":\"0xD4\",\"via\":\"Primitive\"}").unwrap();
        assert_eq!(
            via,
            PropertyOffset::Via {
                offset: 0xD4,
                via: "Primitive".into()
            }
        );
        // Via object missing `via` is an error.
        let bad = serde_json::from_str::<PropertyOffset>("{\"offset\":\"0x1\"}");
        assert!(bad.is_err());
    }

    #[test]
    fn properties_section_lookup() {
        let text = r#"{
            "clientVersion": "version-test",
            "instance": {
                "children_container": "0x70", "name": "0x68", "name_field": "0x0",
                "class_descriptor": "0x18", "class_name_field": "0x8"
            },
            "properties": {
                "BasePart": {
                    "Transparency": "0x118",
                    "Position": { "offset": "0xD4", "via": "Primitive" }
                }
            }
        }"#;
        let file: OffsetFile = serde_json::from_str(text).unwrap();
        let offsets = Offsets::from_file(&file);
        assert_eq!(
            offsets.property("BasePart", "Transparency"),
            Some(&PropertyOffset::Direct(0x118))
        );
        assert_eq!(
            offsets.property("BasePart", "Position"),
            Some(&PropertyOffset::Via {
                offset: 0xD4,
                via: "Primitive".into()
            })
        );
        // Absent class / property → None (→ supported: false).
        assert_eq!(offsets.property("BasePart", "Nope"), None);
        assert_eq!(offsets.property("Humanoid", "Health"), None);
    }

    /// The committed offset file for the currently installed client must
    /// parse against the schema in docs/ARCHITECTURE.md §3.4.
    #[test]
    fn committed_offset_file_parses() {
        let path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../offsets/version-52ce6b53b208434f.json");
        let text = std::fs::read_to_string(&path).expect("offset file must be committed");
        let file: OffsetFile = serde_json::from_str(&text).expect("schema parse");
        assert_eq!(file.client_version, "version-52ce6b53b208434f");
        assert_eq!(file.instance.children_container, 0x70);
        assert_eq!(file.instance.name, 0x68);
        assert_eq!(file.instance.name_field, 0x0);
        assert_eq!(file.instance.class_descriptor, 0x18);
        assert_eq!(file.instance.class_name_field, 0x8);
        let dm = file.datamodel.as_ref().expect("datamodel section");
        assert_eq!(dm.fake_data_model_pointer, Some(0x940d350));
        assert_eq!(dm.fake_data_model_to_data_model, Some(0x1f8));
        // Flattened offsets carry through.
        let offsets = Offsets::from_file(&file);
        assert_eq!(offsets.children_container, 0x70);
        assert_eq!(offsets.class_name_field, 0x8);
        assert_eq!(offsets.fake_data_model_pointer, Some(0x940d350));

        // M1 properties are present and resolve to the verified offsets.
        assert_eq!(
            offsets.property("Humanoid", "Health"),
            Some(&PropertyOffset::Direct(0x184))
        );
        assert_eq!(
            offsets.property("BasePart", "Transparency"),
            Some(&PropertyOffset::Direct(0x118))
        );
        assert_eq!(
            offsets.property("BasePart", "Position"),
            Some(&PropertyOffset::Via {
                offset: 0xD4,
                via: "Primitive".into()
            })
        );
        assert_eq!(
            offsets.property("BasePart", "Anchored"),
            Some(&PropertyOffset::Via {
                offset: 0x1B0,
                via: "Primitive".into()
            })
        );
        assert_eq!(
            offsets.property("Player", "UserId"),
            Some(&PropertyOffset::Direct(0xB8))
        );
        assert_eq!(
            offsets.property("IntValue", "Value"),
            Some(&PropertyOffset::Direct(0xA0))
        );
        // CanCollide verified live at Primitive+0x1BE bit 1 (0x02).
        assert_eq!(
            offsets.property("BasePart", "CanCollide"),
            Some(&PropertyOffset::Via {
                offset: 0x1BE,
                via: "Primitive".into()
            })
        );
    }

    fn mini_dump() -> &'static str {
        r#"{
          "Source": "https://example.test/",
          "Roblox Version": "version-test",
          "Client Version": "0.1.2.3",
          "Client": "RobloxPlayerBeta.exe (Windows x86_64)",
          "Total Offsets": 9,
          "Offsets": {
            "Instance": {
              "NameContainer": 104, "Name": 0, "ChildrenStart": 112,
              "Parent": 96, "ClassDescriptor": 24, "ClassName": 8, "This": 8
            },
            "FakeDataModel": { "Pointer": 155243344, "RealDataModel": 504 },
            "DataModel": { "CreatorId": 408, "GameId": 416 },
            "Humanoid": { "Health": 388, "Health_XML": 388, "MaxHealth": 416 },
            "BasePart": { "Transparency": 280, "Position": 212 }
          }
        }"#
    }

    #[test]
    fn parse_dump_extracts_structural_and_property_offsets() {
        let dump = parse_dump(mini_dump(), "test").unwrap();
        assert_eq!(dump.version.as_deref(), Some("version-test"));
        assert_eq!(dump.client_display_version.as_deref(), Some("0.1.2.3"));
        assert_eq!(dump.platform.as_deref(), Some("windows-x64"));
        assert_eq!(dump.instance.children_container, Some(0x70));
        assert_eq!(dump.instance.name, Some(0x68));
        assert_eq!(dump.instance.name_field, Some(0));
        assert_eq!(dump.instance.class_descriptor, Some(0x18));
        assert_eq!(dump.instance.class_name_field, Some(8));
        assert_eq!(dump.instance.parent, Some(0x60));
        assert_eq!(dump.datamodel.fake_data_model_pointer, Some(0x940D350));
        assert_eq!(dump.datamodel.fake_data_model_to_data_model, Some(0x1F8));
        assert_eq!(dump.datamodel.game_id, Some(0x1A0));
        // Structural classes never leak into `properties`.
        assert_eq!(dump.properties.get("Instance"), None);
        assert_eq!(dump.properties.get("FakeDataModel"), None);
        assert_eq!(dump.properties.get("DataModel"), None);
        assert_eq!(dump.properties["Humanoid"]["Health_XML"], 388);
        assert_eq!(dump.properties["BasePart"]["Position"], 212);
    }

    #[test]
    fn parse_dump_rejects_missing_offsets_object() {
        let err = parse_dump("{\"Source\": \"x\"}", "test").unwrap_err();
        assert!(matches!(err, Error::OffsetsMalformed { .. }));
    }

    #[test]
    fn merge_keeps_existing_entries_and_adds_missing() {
        let mut file: OffsetFile = serde_json::from_str(
            r#"{
            "clientVersion": "version-test",
            "instance": {
                "children_container": "0x70", "name": "0x68",
                "class_descriptor": "0x18", "parent": "0x60"
            },
            "datamodel": {
                "fake_data_model_pointer": "0x940D350",
                "fake_data_model_to_datamodel": "0x1F8",
                "creator_id": "0x198",
                "game_id": "0x1A0"
            },
            "properties": {
                "Humanoid": { "Health": "0x184" },
                "BasePart": { "Position": { "offset": "0xD4", "via": "Primitive" } }
            }
        }"#,
        )
        .unwrap();
        let dump = parse_dump(mini_dump(), "test").unwrap();
        let report = merge(&mut file, &dump);

        // Existing encodings survive verbatim — the Via chain and the
        // live-verified Humanoid.Health (the dump agrees on both values).
        assert_eq!(
            file.properties["Humanoid"]["Health"],
            PropertyOffset::Direct(0x184)
        );
        assert_eq!(
            file.properties["BasePart"]["Position"],
            PropertyOffset::Via {
                offset: 0xD4,
                via: "Primitive".into()
            }
        );
        assert_eq!(report.kept, 2);
        // Missing dump entries were added as Direct.
        assert_eq!(
            report.added,
            vec![
                ("BasePart".to_string(), "Transparency".to_string()),
                ("Humanoid".to_string(), "Health_XML".to_string()),
                ("Humanoid".to_string(), "MaxHealth".to_string()),
            ]
        );
        assert_eq!(
            file.properties["BasePart"]["Transparency"],
            PropertyOffset::Direct(280)
        );
        assert_eq!(report.total, 5);
        // Structural fields agree with the dump → nothing recorded.
        assert!(report.changed_fields.is_empty());
        // Serialization preserves the Via encoding and hex convention.
        let value = serde_json::to_value(&file).unwrap();
        assert_eq!(
            value["properties"]["BasePart"]["Position"],
            serde_json::json!({"offset": "0xD4", "via": "Primitive"})
        );
        assert_eq!(value["instance"]["children_container"], "0x70");
    }

    #[test]
    fn merge_records_changed_structural_fields() {
        let mut file: OffsetFile = serde_json::from_str(
            r#"{
            "clientVersion": "version-test",
            "instance": {
                "children_container": "0x71", "name": "0x68",
                "class_descriptor": "0x18", "parent": "0x60"
            }
        }"#,
        )
        .unwrap();
        let dump = parse_dump(mini_dump(), "test").unwrap();
        let report = merge(&mut file, &dump);
        assert_eq!(file.instance.children_container, 0x70);
        assert!(report
            .changed_fields
            .iter()
            .any(|field| field == "instance.children_container 0x71 -> 0x70"));
        // A file without a datamodel section gets one from the dump.
        assert!(file.datamodel.is_some());
        assert!(report
            .changed_fields
            .iter()
            .any(|field| field.starts_with("datamodel.")));
    }

    #[test]
    fn offset_file_round_trips_unmodeled_top_level_keys() {
        let file: OffsetFile = serde_json::from_str(
            r#"{
            "clientVersion": "version-test",
            "verifiedLive": "keep me",
            "instance": {
                "children_container": "0x70", "name": "0x68",
                "class_descriptor": "0x18"
            },
            "properties": { "Humanoid": { "Health": "0x184" } }
        }"#,
        )
        .unwrap();
        assert_eq!(
            file.extra
                .get("verifiedLive")
                .and_then(serde_json::Value::as_str),
            Some("keep me")
        );
        let value = serde_json::to_value(&file).unwrap();
        assert_eq!(value["clientVersion"], "version-test");
        assert_eq!(value["verifiedLive"], "keep me");
        assert_eq!(value["instance"]["children_container"], "0x70");
        assert_eq!(value["properties"]["Humanoid"]["Health"], "0x184");
    }
}
