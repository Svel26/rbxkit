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
use serde::{Deserialize, Deserializer};

use crate::error::{Error, Result};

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

/// `ClassName -> PropertyName -> PropertyOffset`.
pub type ClassProperties = BTreeMap<String, PropertyOffset>;
/// `ClassName -> ClassProperties`.
pub type PropertiesSection = BTreeMap<String, ClassProperties>;

/// Parsed `offsets/<clientVersion>.json` file (raw, with provenance).
#[derive(Debug, Clone, Deserialize)]
pub struct OffsetFile {
    #[serde(rename = "clientVersion")]
    pub client_version: String,
    #[serde(default, rename = "clientDisplayVersion")]
    pub client_display_version: Option<String>,
    #[serde(default)]
    pub platform: Option<String>,
    #[serde(default)]
    pub source: Option<String>,
    #[serde(default, rename = "retrievedAt")]
    pub retrieved_at: Option<String>,
    #[serde(default)]
    pub checksum: Option<String>,
    pub instance: InstanceSection,
    #[serde(default)]
    pub datamodel: Option<DataModelSection>,
    /// Verified per-class property offsets (docs/ARCHITECTURE.md §3.4).
    /// Absence of a `(class, property)` pair means the property is not
    /// decodable for this client version → report `supported: false`.
    #[serde(default)]
    pub properties: PropertiesSection,
}

#[derive(Debug, Clone, Deserialize)]
pub struct InstanceSection {
    /// `[addr + children_container]` → container object holding
    /// `{ begin@+0x00, end@+0x08 }`; the array at `begin` is 16-byte
    /// `{ object, refcount }` slots.
    #[serde(rename = "children_container", deserialize_with = "hex_u64")]
    pub children_container: u64,
    /// `[addr + name]` → name-container pointer; the SSO string is at
    /// `[container + name_field]` (default 0x0).
    #[serde(rename = "name", deserialize_with = "hex_u64")]
    pub name: u64,
    /// Field offset of the SSO string inside the name container.
    #[serde(
        default = "default_zero",
        rename = "name_field",
        deserialize_with = "hex_u64"
    )]
    pub name_field: u64,
    /// `[addr + class_descriptor]` → class descriptor; `[descriptor +
    /// class_name_field]` (default 0x8) is a pointer to the SSO string
    /// object holding the class name.
    #[serde(rename = "class_descriptor", deserialize_with = "hex_u64")]
    pub class_descriptor: u64,
    /// Field offset of the SSO class-name string inside the descriptor.
    #[serde(
        default = "default_eight",
        rename = "class_name_field",
        deserialize_with = "hex_u64"
    )]
    pub class_name_field: u64,
    /// `[addr + parent]` → parent instance (0 = root).
    #[serde(default, rename = "parent", deserialize_with = "opt_hex_u64")]
    pub parent: Option<u64>,
}

#[derive(Debug, Clone, Deserialize)]
pub struct DataModelSection {
    /// Static RVA in the module image holding a pointer to the
    /// "FakeDataModel" wrapper (reference: FedoraV3/roblox-external-sdk,
    /// lolct/RobloxMemoryAPI).
    #[serde(
        default,
        rename = "fake_data_model_pointer",
        deserialize_with = "opt_hex_u64"
    )]
    pub fake_data_model_pointer: Option<u64>,
    /// Offset inside FakeDataModel where the real DataModel pointer lives.
    #[serde(
        default,
        rename = "fake_data_model_to_datamodel",
        deserialize_with = "opt_hex_u64"
    )]
    pub fake_data_model_to_data_model: Option<u64>,
    #[serde(default, rename = "creator_id", deserialize_with = "opt_hex_u64")]
    pub creator_id: Option<u64>,
    #[serde(default, rename = "game_id", deserialize_with = "opt_hex_u64")]
    pub game_id: Option<u64>,
    #[serde(default, rename = "place_id", deserialize_with = "opt_hex_u64")]
    pub place_id: Option<u64>,
    #[serde(default, rename = "place_version", deserialize_with = "opt_hex_u64")]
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

    let mut searched = String::new();
    for dir in &dirs {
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
        // CanCollide is intentionally absent (supported: false).
        assert_eq!(offsets.property("BasePart", "CanCollide"), None);
    }
}
