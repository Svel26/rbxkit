//! DataModel resolution and instance-tree traversal.
//!
//! Pure reads through [`MemReader`] — no `unsafe` here (docs/DEVELOPMENT.md
//! §4). All instance field chains come from the loaded [`Offsets`]; nothing
//! is hardcoded.
//!
//! Reference layout (verified live on 2026-12-28 against
//! `version-52ce6b53b208434f`; matches rbxoffsets' evidence notes):
//! - children: `[addr+children_container]` → container object holding
//!   `{ begin@+0x00, end@+0x08 }`; the array at `begin` is 16-byte
//!   `{ object, refcount }` slots. (`[addr+0x08]` is a self-pointer, not
//!   an end bound.)
//! - name: SSO string at `[ [addr+name] + name_field ]`;
//! - class: `[ [addr+class_descriptor] + class_name_field ]` → pointer to
//!   an SSO string object holding the class name.
//!
//! Garbage guards (from the reference implementations):
//! - `end <= begin` → no children (empty or freed);
//! - slot count `> 0x1000` → garbage, treat as no children;
//! - first null object slot → stop (array is sparse/padded).

use std::collections::HashSet;

use serde::Serialize;

use crate::error::{Error, Result};
use crate::memory::MemReader;
use crate::offsets::Offsets;

/// Size of one children slot: `{ object, refcount }` (two pointers).
const CHILD_SLOT_SIZE: u64 = 16;
/// Garbage guard: more children than this on one instance means we read a
/// freed/recycled object, not a real child list.
const MAX_CHILDREN_PER_PARENT: u64 = 0x1000;
/// Default cap on children dumped per instance (CLI `--max-children`).
pub const DEFAULT_MAX_CHILDREN: usize = 1024;
/// Default cap on total nodes (protects against pathological worlds).
pub const DEFAULT_MAX_NODES: usize = 100_000;

/// One node of a dumped tree.
///
/// JSON schema: docs/ARCHITECTURE.md §5.1 (`name`, `class`, `path`,
/// `children` plus optional diagnostic flags).
#[derive(Debug, Clone, Serialize)]
pub struct TreeNode {
    /// Remote instance address (internal identity for diffing; omitted from JSON).
    #[serde(skip)]
    pub addr: u64,
    /// Instance name (`?` when unreadable — stale offsets / GC'd pointer).
    pub name: String,
    /// Instance class name (`?` when unreadable).
    #[serde(rename = "class")]
    pub class: String,
    /// Dot-separated path from the DataModel root ("" for the root).
    pub path: String,
    pub children: Vec<TreeNode>,
    /// Children were cut off (depth limit, `--max-children`, or node budget).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub truncated: Option<bool>,
    /// This instance already appears elsewhere in the dump (shared ref /
    /// cycle); children intentionally omitted.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub repeat: Option<bool>,
    /// Reading this node's fields failed (offsets stale, GC race, ...).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub error: Option<String>,
}

/// Knobs for [`walk`].
#[derive(Debug, Clone)]
pub struct TreeOptions {
    /// Maximum levels below the root node (`None` = unlimited, bounded by
    /// `max_nodes`).
    pub max_depth: Option<u32>,
    pub max_children: usize,
    pub max_nodes: usize,
}

impl Default for TreeOptions {
    fn default() -> Self {
        Self {
            max_depth: None,
            max_children: DEFAULT_MAX_CHILDREN,
            max_nodes: DEFAULT_MAX_NODES,
        }
    }
}

/// Result of a tree walk.
#[derive(Debug)]
pub struct TreeDump {
    pub root: TreeNode,
    /// True if any node hit a truncation limit.
    pub truncated: bool,
    pub nodes: usize,
}

/// Resolve the DataModel instance address via the FakeDataModel chain:
/// `[module_base + fake_data_model_pointer]` → FakeDataModel →
/// `[fake + fake_data_model_to_data_model]` → DataModel.
///
/// The result is validated by reading its class name (must be `DataModel`),
/// so a stale chain fails loudly instead of dumping garbage.
pub fn find_data_model<R: MemReader>(mem: &R, offsets: &Offsets, module_base: u64) -> Result<u64> {
    let (Some(fdm_ptr_rva), Some(to_dm)) = (
        offsets.fake_data_model_pointer,
        offsets.fake_data_model_to_data_model,
    ) else {
        return Err(Error::DataModelNotFound { fake: 0, real: 0 });
    };
    let fake = mem.read_u64(module_base + fdm_ptr_rva)?;
    if fake < 0x10_000 {
        return Err(Error::DataModelNotFound { fake, real: 0 });
    }
    let dm = mem.read_u64(fake + to_dm)?;
    if dm < 0x10_000 {
        return Err(Error::DataModelNotFound { fake, real: dm });
    }
    let class = read_class(mem, offsets, dm)?;
    if class != "DataModel" {
        return Err(Error::DataModelNotFound { fake, real: dm });
    }
    Ok(dm)
}

/// Walk the tree rooted at `root_addr`.
pub fn walk<R: MemReader>(
    mem: &R,
    offsets: &Offsets,
    root_addr: u64,
    opts: &TreeOptions,
) -> Result<TreeDump> {
    let mut walker = Walker {
        mem,
        offsets,
        opts,
        visited: HashSet::new(),
        nodes: 0,
        truncated: false,
    };
    let root = walker.node(root_addr, "", 0);
    Ok(TreeDump {
        root,
        truncated: walker.truncated,
        nodes: walker.nodes,
    })
}

/// Resolve a dot-separated path (e.g. `Workspace.Baseplate`) relative to
/// `root_addr`, returning the instance address. Unreadable names count as
/// "not found" rather than failing the walk.
pub fn resolve_path<R: MemReader>(
    mem: &R,
    offsets: &Offsets,
    root_addr: u64,
    path: &str,
) -> Result<u64> {
    let mut addr = root_addr;
    let mut walked = String::new();
    for segment in path.split('.').filter(|s| !s.is_empty()) {
        let children = read_children(mem, offsets, addr)?;
        let mut found = None;
        for child in children {
            if let Ok(name) = read_name(mem, offsets, child) {
                if name == segment {
                    found = Some(child);
                    break;
                }
            }
        }
        match found {
            Some(child) => {
                addr = child;
                if walked.is_empty() {
                    walked = segment.to_string();
                } else {
                    walked.push('.');
                    walked.push_str(segment);
                }
            }
            None => {
                return Err(Error::PathNotFound {
                    parent: walked,
                    segment: segment.to_string(),
                })
            }
        }
    }
    Ok(addr)
}

// ---- field reads (shared by the walker, resolve_path, and probes) ----

/// Read an instance's name (`""` when the chain yields nothing).
pub fn read_name<R: MemReader>(mem: &R, offsets: &Offsets, addr: u64) -> Result<String> {
    let container = mem.read_u64(addr + offsets.name_container)?;
    if container < 0x1000 {
        return Ok(String::new());
    }
    mem.read_string(container + offsets.name_field)
}

/// Read an instance's class name (`""` when the chain yields nothing).
pub fn read_class<R: MemReader>(mem: &R, offsets: &Offsets, addr: u64) -> Result<String> {
    let descriptor = mem.read_u64(addr + offsets.class_descriptor)?;
    if descriptor < 0x1000 {
        return Ok(String::new());
    }
    // The descriptor holds a *pointer* to the string object at
    // `class_name_field`; the SSO string itself lives at that pointer.
    let string_object = mem.read_u64(descriptor + offsets.class_name_field)?;
    if string_object < 0x1000 {
        return Ok(String::new());
    }
    mem.read_string(string_object)
}

/// Read an instance's children (object addresses, in slot order).
pub fn read_children<R: MemReader>(mem: &R, offsets: &Offsets, addr: u64) -> Result<Vec<u64>> {
    // `[addr + children_container]` → container `{ begin@+0x00, end@+0x08 }`
    // (rbxoffsets: "indirect array of stride 16"). The array at `begin` is
    // 16-byte `{ object, refcount }` slots; every element's Parent points
    // back to `addr` (verified live 2026-12-28).
    let container = mem.read_u64(addr + offsets.children_container)?;
    if container < 0x1000 {
        return Ok(Vec::new());
    }
    let begin = mem.read_u64(container)?;
    let end = mem.read_u64(container + 8)?;
    if end <= begin {
        // Empty list, or freed/recycled memory: treat as no children.
        return Ok(Vec::new());
    }
    let count = (end - begin) / CHILD_SLOT_SIZE;
    if count == 0 || count > MAX_CHILDREN_PER_PARENT {
        return Ok(Vec::new());
    }
    let mut buf = vec![0u8; (count * CHILD_SLOT_SIZE) as usize];
    mem.read_bytes(begin, &mut buf)?;
    let mut out = Vec::with_capacity(count as usize);
    let mut offset = 0;
    while offset + 8 <= buf.len() {
        let mut object = [0u8; 8];
        object.copy_from_slice(&buf[offset..offset + 8]);
        let object = u64::from_le_bytes(object);
        if object == 0 {
            break; // sparse/padded array: stop at the first null slot
        }
        out.push(object);
        offset += CHILD_SLOT_SIZE as usize;
    }
    Ok(out)
}

/// Depth-first search from `root_addr`. Calls `visit(class, name, addr)`
/// for every instance encountered (pre-order); traversal stops early when
/// `visit` returns `true`, when `max_nodes` is exhausted, or when the tree
/// ends. A visited-set prevents revisiting shared references.
pub fn search<R: MemReader>(
    mem: &R,
    offsets: &Offsets,
    root_addr: u64,
    max_nodes: usize,
    visit: &mut dyn FnMut(&str, &str, u64) -> bool,
) -> Result<()> {
    let mut stack = vec![root_addr];
    let mut visited = HashSet::new();
    let mut nodes = 0usize;
    while let Some(addr) = stack.pop() {
        if !visited.insert(addr) {
            continue;
        }
        nodes += 1;
        if nodes > max_nodes {
            return Ok(());
        }
        let class = read_class(mem, offsets, addr).unwrap_or_default();
        let name = read_name(mem, offsets, addr).unwrap_or_default();
        if visit(&class, &name, addr) {
            return Ok(());
        }
        for child in read_children(mem, offsets, addr)? {
            stack.push(child);
        }
    }
    Ok(())
}

struct Walker<'a, R: MemReader> {
    mem: &'a R,
    offsets: &'a Offsets,
    opts: &'a TreeOptions,
    visited: HashSet<u64>,
    nodes: usize,
    truncated: bool,
}

impl<'a, R: MemReader> Walker<'a, R> {
    fn node(&mut self, addr: u64, parent_path: &str, depth: u32) -> TreeNode {
        self.nodes += 1;

        // Name/class degrade to "?" instead of failing the whole dump —
        // partial trees are still useful while debugging offsets.
        let mut error = None;
        let name = match read_name(self.mem, self.offsets, addr) {
            Ok(name) if !name.is_empty() => name,
            Ok(_) => "?".to_string(),
            Err(e) => {
                error.get_or_insert(format!("name: {e}"));
                "?".to_string()
            }
        };
        let class = match read_class(self.mem, self.offsets, addr) {
            Ok(class) if !class.is_empty() => class,
            Ok(_) => "?".to_string(),
            Err(e) => {
                error.get_or_insert(format!("class: {e}"));
                "?".to_string()
            }
        };
        let path = if depth == 0 {
            String::new() // root: path is "" (schema §5.1)
        } else if parent_path.is_empty() {
            name.clone()
        } else {
            format!("{parent_path}.{name}")
        };

        let mut node = TreeNode {
            addr,
            name,
            class,
            path,
            children: Vec::new(),
            truncated: None,
            repeat: None,
            error,
        };

        // Depth limit.
        if let Some(max_depth) = self.opts.max_depth {
            if depth >= max_depth {
                node.truncated = Some(true);
                self.truncated = true;
                return node;
            }
        }

        // Cycle / shared-reference guard.
        if !self.visited.insert(addr) {
            node.repeat = Some(true);
            return node;
        }

        // Total-node budget.
        if self.nodes > self.opts.max_nodes {
            node.truncated = Some(true);
            self.truncated = true;
            return node;
        }

        match read_children(self.mem, self.offsets, addr) {
            Ok(children) => {
                let mut cut = false;
                for (i, child) in children.iter().enumerate() {
                    if i >= self.opts.max_children || self.nodes >= self.opts.max_nodes {
                        cut = true;
                        break;
                    }
                    node.children.push(self.node(*child, &node.path, depth + 1));
                }
                if cut {
                    node.truncated = Some(true);
                    self.truncated = true;
                }
            }
            Err(e) => node.error = Some(format!("children: {e}")),
        }
        node
    }
}

#[cfg(test)]
mod tests {
    use super::*;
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

        fn set_u64(&mut self, addr: u64, v: u64) {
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

    #[test]
    fn walk_stops_at_max_nodes_and_skips_addr_in_json() {
        let mut mem = MockMem::default();
        mem.alloc(0x10_0000, 0x100) // root
            .alloc(0x11_0000, 0x100) // c1
            .alloc(0x12_0000, 0x100) // c2
            .alloc(0x13_0000, 0x100) // c3
            .alloc(0x20_0000, 0x200) // strings
            .alloc(0x30_0000, 0x100) // descriptors
            .alloc(0x40_0000, 0x100); // children container + array

        let set_inst = |mem: &mut MockMem, addr: u64, slot: u64, name: &str, class: &str| {
            let name_addr = 0x20_0000 + slot * 0x40;
            let class_addr = name_addr + 0x20;
            let desc_addr = 0x30_0000 + slot * 0x20;
            mem.set_sso(name_addr, name);
            mem.set_sso(class_addr, class);
            mem.set_u64(desc_addr + 8, class_addr);
            mem.set_u64(addr + 0x18, desc_addr);
            mem.set_u64(addr + 0x68, name_addr);
        };

        set_inst(&mut mem, 0x10_0000, 0, "Root", "DataModel");
        set_inst(&mut mem, 0x11_0000, 1, "A", "Part");
        set_inst(&mut mem, 0x12_0000, 2, "B", "Part");
        set_inst(&mut mem, 0x13_0000, 3, "C", "Part");

        // Root has 3 children.
        mem.set_u64(0x10_0000 + 0x70, 0x40_0000);
        mem.set_u64(0x40_0000, 0x40_0010);
        mem.set_u64(0x40_0008, 0x40_0040);
        for (i, child) in [0x11_0000u64, 0x12_0000, 0x13_0000].into_iter().enumerate() {
            mem.set_u64(0x40_0010 + i as u64 * 16, child);
            mem.set_u64(0x40_0010 + i as u64 * 16 + 8, 1);
        }

        let offsets = Offsets {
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
            properties: BTreeMap::new(),
        };
        let dump = walk(
            &mem,
            &offsets,
            0x10_0000,
            &TreeOptions {
                max_depth: None,
                max_children: 100,
                max_nodes: 2,
            },
        )
        .unwrap();
        assert_eq!(dump.nodes, 2);
        assert!(dump.truncated);
        assert_eq!(dump.root.children.len(), 1);
        assert_eq!(dump.root.children[0].addr, 0x11_0000);
        let json = serde_json::to_value(&dump.root).unwrap();
        assert!(json.get("addr").is_none());
    }
}
