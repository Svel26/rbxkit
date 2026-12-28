//! `watch` — snapshot-diff event engine (docs/ARCHITECTURE.md §3.5).
//!
//! Polls a set of watched properties (default 4 Hz) and — with `tree` —
//! diffs the instance tree and the Players list at 0.5 Hz (tree walks are
//! the expensive operation). Each pass diffs the decoded snapshot against
//! the previous one and emits §5.3 events into the caller's channel.
//!
//! Plain threads + channels, no async runtime (§4). The loop is generic
//! over [`MemReader`] and keeps state only between passes; watch is
//! stateless across runs.
//!
//! Change detection:
//! - property change → re-read via [`crate::props::get`]; numbers compare
//!   with an absolute epsilon (f32 round-trip noise), everything else
//!   compares exactly;
//! - instance added/removed → whole-tree `path → class` set diff;
//! - player added/left → `Players` children diff (name → userId).

use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::Sender;
use std::time::{Duration, Instant};

use serde::Serialize;
use serde_json::Value;

use crate::datamodel::{self, TreeNode, TreeOptions};
use crate::memory::MemReader;
use crate::offsets::Offsets;
use crate::props::{self, GetResult};
use crate::time::utc_now_rfc3339;

/// Default property poll rate in Hz (docs/ARCHITECTURE.md §3.5).
pub const DEFAULT_HZ: u32 = 4;
/// Tree/player poll period: 0.5 Hz.
const TREE_INTERVAL: Duration = Duration::from_secs(2);
/// Absolute epsilon for numeric change detection: covers last-bit f32
/// round-trip noise without masking real gameplay changes.
const FLOAT_EPSILON: f64 = 1e-6;

/// One watched `<path>.<property>` pair.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
pub struct WatchSpec {
    pub path: String,
    pub property: String,
}

impl WatchSpec {
    /// Parse `Workspace.Baseplate.Position` — split at the LAST dot, the
    /// same syntax `rbx get` accepts. `None` when there is no dot or either
    /// side is empty.
    pub fn parse(spec: &str) -> Option<Self> {
        let (path, property) = spec.rsplit_once('.')?;
        if path.is_empty() || property.is_empty() {
            return None;
        }
        Some(Self {
            path: path.to_string(),
            property: property.to_string(),
        })
    }

    /// `path.property` as it appears in §5.3 events.
    pub fn display(&self) -> String {
        format!("{}.{}", self.path, self.property)
    }
}

/// One NDJSON event (schema: docs/ARCHITECTURE.md §5.3).
#[derive(Debug, Clone, Serialize)]
#[serde(tag = "event", rename_all = "snake_case")]
pub enum WatchEvent {
    PropertyChanged {
        ts: String,
        path: String,
        old: Value,
        new: Value,
    },
    InstanceAdded {
        ts: String,
        path: String,
        class: String,
    },
    InstanceRemoved {
        ts: String,
        path: String,
        class: String,
    },
    PlayerJoined {
        ts: String,
        name: String,
        #[serde(rename = "userId")]
        user_id: u64,
    },
    PlayerLeft {
        ts: String,
        name: String,
        #[serde(rename = "userId")]
        user_id: u64,
    },
}

/// What to watch and how often.
#[derive(Debug, Clone)]
pub struct WatchOptions {
    /// Property specs to diff every tick.
    pub specs: Vec<WatchSpec>,
    /// Also diff the instance tree + Players children (0.5 Hz).
    pub tree: bool,
    /// Property poll rate in Hz; the tree rate is fixed at 0.5 Hz.
    pub hz: u32,
}

/// Poll until `stop` is set, sending §5.3 events into `tx`.
///
/// The first pass establishes baselines only (no events); a change is
/// reported on the pass that observes it, so `--hz 4` guarantees detection
/// within two poll intervals of the change (M1 acceptance).
pub fn run<R: MemReader>(
    mem: &R,
    offsets: &Offsets,
    data_model: u64,
    options: &WatchOptions,
    stop: &AtomicBool,
    tx: Sender<WatchEvent>,
) {
    let mut baselines: HashMap<WatchSpec, Value> = HashMap::new();
    let mut tree: HashMap<u64, (String, String)> = HashMap::new();
    let mut players: HashMap<String, u64> = HashMap::new();
    let mut have_tree = false;
    let mut have_players = false;

    let interval = Duration::from_secs_f64(1.0 / f64::from(options.hz.max(1)));
    let mut next_tree = Instant::now(); // tree pass runs on the first tick

    while !stop.load(Ordering::Relaxed) {
        for spec in &options.specs {
            match props::get(mem, offsets, data_model, &spec.path, &spec.property) {
                Ok(GetResult::Supported { value, .. }) => {
                    if let Some(old) = baselines.get(spec) {
                        if value_changed(old, &value) {
                            let _ = tx.send(WatchEvent::PropertyChanged {
                                ts: utc_now_rfc3339(),
                                path: spec.display(),
                                old: old.clone(),
                                new: value.clone(),
                            });
                        }
                    }
                    baselines.insert(spec.clone(), value);
                }
                Ok(GetResult::Unsupported { .. }) => {}
                Err(_) => {
                    // Gone/unreadable: drop the baseline so a later
                    // re-appearance starts fresh instead of diffing across
                    // the gap.
                    baselines.remove(spec);
                }
            }
        }

        if options.tree && Instant::now() >= next_tree {
            if let Some(snapshot) = tree_snapshot(mem, offsets, data_model) {
                if have_tree {
                    for (path, class, added) in diff_maps(&tree, &snapshot) {
                        let _ = tx.send(if added {
                            WatchEvent::InstanceAdded {
                                ts: utc_now_rfc3339(),
                                path,
                                class,
                            }
                        } else {
                            WatchEvent::InstanceRemoved {
                                ts: utc_now_rfc3339(),
                                path,
                                class,
                            }
                        });
                    }
                }
                tree = snapshot;
                have_tree = true;
            }
            if let Some(snapshot) = player_snapshot(mem, offsets, data_model) {
                if have_players {
                    for (name, user_id, joined) in diff_players(&players, &snapshot) {
                        let _ = tx.send(if joined {
                            WatchEvent::PlayerJoined {
                                ts: utc_now_rfc3339(),
                                name,
                                user_id,
                            }
                        } else {
                            WatchEvent::PlayerLeft {
                                ts: utc_now_rfc3339(),
                                name,
                                user_id,
                            }
                        });
                    }
                }
                players = snapshot;
                have_players = true;
            }
            next_tree = Instant::now() + TREE_INTERVAL;
        }

        // Sleep until the next property tick, in bounded chunks so `stop`
        // is observed within ~25 ms.
        let wake = Instant::now() + interval;
        loop {
            let now = Instant::now();
            if now >= wake || stop.load(Ordering::Relaxed) {
                break;
            }
            let chunk = wake
                .saturating_duration_since(now)
                .min(Duration::from_millis(25));
            std::thread::sleep(chunk);
        }
    }
}

/// Numeric-aware change detection: compares integers exactly, floats with
/// an absolute epsilon (f32 round-trip noise), and recurses into arrays and
/// objects so `Vector3` / `CFrame` / `Color3` get epsilon tolerance too.
fn value_changed(old: &Value, new: &Value) -> bool {
    match (old, new) {
        (Value::Number(a), Value::Number(b)) => {
            if let (Some(ai), Some(bi)) = (a.as_i64(), b.as_i64()) {
                return ai != bi;
            }
            if let (Some(au), Some(bu)) = (a.as_u64(), b.as_u64()) {
                return au != bu;
            }
            let (af, bf) = (
                a.as_f64().unwrap_or_default(),
                b.as_f64().unwrap_or_default(),
            );
            (af - bf).abs() > FLOAT_EPSILON
        }
        (Value::Array(a), Value::Array(b)) => {
            a.len() != b.len() || a.iter().zip(b.iter()).any(|(x, y)| value_changed(x, y))
        }
        (Value::Object(a), Value::Object(b)) => {
            a.len() != b.len()
                || a.iter()
                    .any(|(k, v)| b.get(k).is_none_or(|bv| value_changed(v, bv)))
        }
        _ => old != new,
    }
}

/// Flatten a tree dump to `addr → (path, class)` (root and error nodes skipped).
fn tree_snapshot<R: MemReader>(
    mem: &R,
    offsets: &Offsets,
    data_model: u64,
) -> Option<HashMap<u64, (String, String)>> {
    let dump = datamodel::walk(mem, offsets, data_model, &TreeOptions::default()).ok()?;
    let mut snapshot = HashMap::new();
    flatten(&dump.root, &mut snapshot);
    Some(snapshot)
}

fn flatten(node: &TreeNode, out: &mut HashMap<u64, (String, String)>) {
    if !node.path.is_empty() && node.error.is_none() {
        out.insert(node.addr, (node.path.clone(), node.class.clone()));
    }
    for child in &node.children {
        flatten(child, out);
    }
}

/// `name → userId` for every `Player` under `Players`.
fn player_snapshot<R: MemReader>(
    mem: &R,
    offsets: &Offsets,
    data_model: u64,
) -> Option<HashMap<String, u64>> {
    let players_addr = datamodel::resolve_path(mem, offsets, data_model, "Players").ok()?;
    let children = datamodel::read_children(mem, offsets, players_addr).ok()?;
    let mut snapshot = HashMap::new();
    for child in children {
        let Ok(name) = datamodel::read_name(mem, offsets, child) else {
            continue;
        };
        let Ok(class) = datamodel::read_class(mem, offsets, child) else {
            continue;
        };
        if class != "Player" || name.is_empty() {
            continue;
        }
        // UserId directly on the known Player address (avoids re-walking DataModel).
        let user_id =
            match props::read_property(mem, offsets, &format!("Players.{name}"), child, "UserId") {
                Ok(GetResult::Supported { value, .. }) => value.as_u64(),
                _ => None,
            };
        if let Some(user_id) = user_id {
            snapshot.insert(name, user_id);
        }
    }
    Some(snapshot)
}

/// Address-keyed snapshot diff: `(path, class, added)` for every instance
/// added, removed, or moved/renamed (same addr with a different path), sorted
/// for stable output. Keying by address prevents duplicate-name siblings from
/// collapsing into a single entry.
fn diff_maps(
    old: &HashMap<u64, (String, String)>,
    new: &HashMap<u64, (String, String)>,
) -> Vec<(String, String, bool)> {
    let mut events = Vec::new();
    for (addr, (new_path, new_class)) in new {
        match old.get(addr) {
            None => events.push((new_path.clone(), new_class.clone(), true)),
            Some((old_path, old_class)) if old_path != new_path => {
                events.push((old_path.clone(), old_class.clone(), false));
                events.push((new_path.clone(), new_class.clone(), true));
            }
            Some(_) => {}
        }
    }
    for (addr, (old_path, old_class)) in old {
        if !new.contains_key(addr) {
            events.push((old_path.clone(), old_class.clone(), false));
        }
    }
    events.sort_by(|a, b| (&a.0, a.2).cmp(&(&b.0, b.2)));
    events
}

/// Player diff: `(name, userId, joined)`, sorted for stable output.
fn diff_players(
    old: &HashMap<String, u64>,
    new: &HashMap<String, u64>,
) -> Vec<(String, u64, bool)> {
    let mut events = Vec::new();
    for (name, user_id) in new {
        if !old.contains_key(name) {
            events.push((name.clone(), *user_id, true));
        }
    }
    for (name, user_id) in old {
        if !new.contains_key(name) {
            events.push((name.clone(), *user_id, false));
        }
    }
    events.sort_by(|a, b| (&a.0, a.2).cmp(&(&b.0, b.2)));
    events
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn spec_parse_splits_at_last_dot() {
        let spec = WatchSpec::parse("Workspace.Mob.Humanoid.Health").unwrap();
        assert_eq!(spec.path, "Workspace.Mob.Humanoid");
        assert_eq!(spec.property, "Health");
        assert_eq!(spec.display(), "Workspace.Mob.Humanoid.Health");
        assert!(WatchSpec::parse("no-dot").is_none());
        assert!(WatchSpec::parse(".Health").is_none());
        assert!(WatchSpec::parse("Trailing.").is_none());
    }

    #[test]
    fn value_change_uses_epsilon_for_numbers() {
        assert!(!value_changed(&json!(100.0), &json!(100.0000001)));
        assert!(value_changed(&json!(100.0), &json!(75.5)));
        assert!(!value_changed(&json!(1666300243u64), &json!(1666300243u64)));
        assert!(value_changed(&json!(true), &json!(false)));
        assert!(value_changed(&json!("a"), &json!("b")));
        assert!(!value_changed(&json!(null), &json!(null)));
        assert!(value_changed(&json!(null), &json!(1.0)));
        // Objects and arrays compare recursively with float epsilon.
        assert!(!value_changed(&json!({"x": 1}), &json!({"x": 1})));
        assert!(value_changed(&json!({"x": 1}), &json!({"x": 2})));
        assert!(!value_changed(
            &json!({"x": 1.0, "y": 2.0, "z": 3.0}),
            &json!({"x": 1.0000001, "y": 1.9999999, "z": 3.0})
        ));
        assert!(value_changed(
            &json!({"position": {"x": 1.0, "y": 2.0, "z": 3.0}}),
            &json!({"position": {"x": 1.0, "y": 2.1, "z": 3.0}})
        ));
        assert!(!value_changed(&json!([1.0, 2.0]), &json!([1.0000001, 2.0])));
        assert!(value_changed(&json!([1.0, 2.0]), &json!([1.0, 2.5])));
        assert!(!value_changed(&json!(1666300243u64), &json!(1666300243u64)));
        assert!(value_changed(&json!(1666300243u64), &json!(1666300244u64)));
    }

    #[test]
    fn snapshot_diff_reports_added_and_removed() {
        let old: HashMap<u64, (String, String)> = [
            (0x10, ("Workspace.A".to_string(), "Part".to_string())),
            (0x20, ("Workspace.B".to_string(), "Model".to_string())),
        ]
        .into_iter()
        .collect();
        let new: HashMap<u64, (String, String)> = [
            (0x20, ("Workspace.B".to_string(), "Model".to_string())),
            (0x30, ("Workspace.C".to_string(), "Model".to_string())),
        ]
        .into_iter()
        .collect();
        let events = diff_maps(&old, &new);
        assert_eq!(
            events,
            vec![
                ("Workspace.A".to_string(), "Part".to_string(), false),
                ("Workspace.C".to_string(), "Model".to_string(), true),
            ]
        );
    }

    #[test]
    fn snapshot_diff_tracks_duplicate_names_and_renames_by_addr() {
        // Two siblings both named `Workspace.Part`. Adding a third must emit
        // an add event; renaming an existing one must emit remove + add.
        let old: HashMap<u64, (String, String)> = [
            (0x10, ("Workspace.Part".to_string(), "Part".to_string())),
            (0x20, ("Workspace.Part".to_string(), "Part".to_string())),
        ]
        .into_iter()
        .collect();
        let new: HashMap<u64, (String, String)> = [
            (0x10, ("Workspace.Part".to_string(), "Part".to_string())),
            (0x20, ("Workspace.Renamed".to_string(), "Part".to_string())),
            (0x30, ("Workspace.Part".to_string(), "Part".to_string())),
        ]
        .into_iter()
        .collect();
        let events = diff_maps(&old, &new);
        assert_eq!(
            events,
            vec![
                ("Workspace.Part".to_string(), "Part".to_string(), false),
                ("Workspace.Part".to_string(), "Part".to_string(), true),
                ("Workspace.Renamed".to_string(), "Part".to_string(), true),
            ]
        );
    }

    #[test]
    fn player_diff_reports_joined_and_left() {
        let old: HashMap<String, u64> = [("ann".to_string(), 1u64)].into_iter().collect();
        let new: HashMap<String, u64> = [("bob".to_string(), 2u64)].into_iter().collect();
        let events = diff_players(&old, &new);
        assert_eq!(
            events,
            vec![
                ("ann".to_string(), 1u64, false),
                ("bob".to_string(), 2u64, true),
            ]
        );
    }

    #[test]
    fn events_serialize_to_the_section_5_3_shape() {
        let event = WatchEvent::PropertyChanged {
            ts: "2026-12-28T12:00:00Z".into(),
            path: "Workspace.Mob.Humanoid.Health".into(),
            old: json!(100.0),
            new: json!(75.5),
        };
        assert_eq!(
            serde_json::to_value(event).unwrap(),
            json!({
                "ts": "2026-12-28T12:00:00Z",
                "event": "property_changed",
                "path": "Workspace.Mob.Humanoid.Health",
                "old": 100.0,
                "new": 75.5,
            })
        );
        let joined = WatchEvent::PlayerJoined {
            ts: "t".into(),
            name: "Player1".into(),
            user_id: 123,
        };
        assert_eq!(
            serde_json::to_value(joined).unwrap(),
            json!({"ts": "t", "event": "player_joined", "name": "Player1", "userId": 123})
        );
    }
}
