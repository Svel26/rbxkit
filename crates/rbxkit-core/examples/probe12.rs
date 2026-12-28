//! Probe 12: resolve the last M1 §3.3 gaps on Arsenal (game #2).
//!
//!   A. Collect map parts (Workspace, filtered off character bodies) + HRP +
//!      SpawnLocation + a weapon-model part.
//!   B. Material: scan prim+0..0x300 for u16 in the Material enum set.
//!   C. Color: scan BasePart+0x100..0x140 and prim for 3 consecutive f32 in [0,1].
//!   D. Anchored / CanCollide: byte-separation analysis on the flags byte
//!      (prim+0x1be) using SpawnLocation+map (anchored) vs character+HRP.
//!   E. Humanoid.Team: wider pointer scan (0..0x1000, more tag masks).
//!   F. ClockTime: Lighting+0xb0 (theo candidate) + neighbours, f32 in [0,24).
//!   G. Archivable / RobloxLocked: inspect Instance+0x78 region for stable bits.
//!
//! Run: `cargo run -p rbxkit-core --example probe12`

use rbxkit_core::attach::Attachment;
use rbxkit_core::datamodel;
use rbxkit_core::memory::{MemReader, Memory};
use rbxkit_core::offsets::Offsets;

fn u8_at(mem: &Memory, addr: u64) -> Option<u8> {
    let mut b = [0u8; 1];
    mem.read_bytes(addr, &mut b).ok()?;
    Some(b[0])
}
fn u16_at(mem: &Memory, addr: u64) -> Option<u16> {
    let mut b = [0u8; 2];
    mem.read_bytes(addr, &mut b).ok()?;
    Some(u16::from_le_bytes(b))
}
fn f32_at(mem: &Memory, addr: u64) -> Option<f32> {
    let mut b = [0u8; 4];
    mem.read_bytes(addr, &mut b).ok()?;
    Some(f32::from_le_bytes(b))
}
fn vec3_at(mem: &Memory, addr: u64) -> Option<[f32; 3]> {
    Some([
        f32_at(mem, addr)?,
        f32_at(mem, addr + 4)?,
        f32_at(mem, addr + 8)?,
    ])
}
fn fmt_vec(v: [f32; 3]) -> String {
    format!("({:.3}, {:.3}, {:.3})", v[0], v[1], v[2])
}
fn ptr(mem: &Memory, addr: u64) -> Option<u64> {
    let v = mem.read_u64(addr).ok()?;
    if (0x1000..0x0001_0000_0000_0000).contains(&v) {
        Some(v)
    } else {
        None
    }
}
fn parent_of(mem: &Memory, offsets: &Offsets, addr: u64) -> Option<u64> {
    let off = offsets.parent.unwrap_or(0x60);
    ptr(mem, addr + off)
}
fn describe(mem: &Memory, offsets: &Offsets, addr: u64) -> String {
    let class = datamodel::read_class(mem, offsets, addr).unwrap_or_default();
    let name = datamodel::read_name(mem, offsets, addr).unwrap_or_default();
    format!("{addr:#x} class={class:?} name={name:?}")
}
fn hexdump(mem: &Memory, addr: u64, len: usize) -> String {
    let mut out = String::new();
    let mut off = 0usize;
    while off < len {
        let n = 8.min(len - off);
        let mut buf = vec![0u8; n];
        match mem.read_bytes(addr + off as u64, &mut buf) {
            Ok(()) => {
                let hex: String = buf
                    .iter()
                    .map(|b| format!("{b:02x}"))
                    .collect::<Vec<_>>()
                    .join(" ");
                let ascii: String = buf
                    .iter()
                    .map(|b| {
                        if b.is_ascii_graphic() {
                            *b as char
                        } else {
                            '.'
                        }
                    })
                    .collect();
                out.push_str(&format!("  +{off:#04x}: {hex:<24} {ascii}\n"));
            }
            Err(_) => out.push_str(&format!("  +{off:#04x}: <unreadable>\n")),
        }
        off += n;
    }
    out
}

const MATERIALS: &[(u16, &str)] = &[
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
fn material_name(v: u16) -> Option<&'static str> {
    MATERIALS.iter().find(|(m, _)| *m == v).map(|(_, n)| *n)
}

/// R6/R15 character body-part names (used to filter map parts out).
fn is_body_part(name: &str) -> bool {
    const BODY: &[&str] = &[
        "Head",
        "HeadHB",
        "Face",
        "Torso",
        "UpperTorso",
        "LowerTorso",
        "LeftArm",
        "RightArm",
        "LeftHand",
        "RightHand",
        "LeftLowerArm",
        "RightLowerArm",
        "LeftUpperArm",
        "RightUpperArm",
        "LeftLeg",
        "RightLeg",
        "LeftFoot",
        "RightFoot",
        "LeftLowerLeg",
        "RightLowerLeg",
        "LeftUpperLeg",
        "RightUpperLeg",
        "HumanoidRootPart",
        "LeftFootFDEXtra",
        "RightFootFDEXtra",
        "SmokeAtom",
        "Char",
        "Child",
    ];
    BODY.contains(&name)
}

fn main() {
    let att = Attachment::attach(None).expect("attach");
    let mem = Memory::new(att.handle());
    let file =
        rbxkit_core::offsets::load(None, &att.client_version).expect("offset file for client");
    let offsets = Offsets::from_file(&file);
    let dm = datamodel::find_data_model(&mem, &offsets, att.module_base).expect("datamodel");
    println!("dm = {dm:#x}  client = {}", att.client_version);

    // ---- A. collect ----
    let mut workspace = None;
    let mut hrp = None;
    let mut spawns: Vec<u64> = Vec::new();
    let mut humanoids: Vec<u64> = Vec::new();
    let mut lighting = None;
    let mut all_parts: Vec<(u64, String)> = Vec::new();
    let _weapon_models: Vec<(u64, String)> = Vec::new();

    datamodel::search(&mem, &offsets, dm, 500_000, &mut |class, name, addr| {
        match class {
            "Workspace" => {
                if workspace.is_none() {
                    workspace = Some(addr);
                }
            }
            "Lighting" => {
                if lighting.is_none() {
                    lighting = Some(addr);
                }
            }
            "Humanoid" => {
                if humanoids.len() < 8 {
                    humanoids.push(addr);
                }
            }
            "SpawnLocation" => {
                if spawns.len() < 4 {
                    spawns.push(addr);
                }
            }
            "Part" | "MeshPart" if all_parts.len() < 800 => {
                all_parts.push((addr, name.to_string()));
            }
            _ => {}
        }
        false
    })
    .expect("search");

    // map parts = Workspace parts that are NOT body parts
    let map_parts: Vec<(u64, String)> = all_parts
        .iter()
        .filter(|(_, n)| !is_body_part(n))
        .take(16)
        .cloned()
        .collect();
    println!(
        "workspace={workspace:?} lighting={lighting:?} hrp={hrp:?} spawns={} humanoids={} all_parts={} map_parts={}",
        spawns.len(),
        humanoids.len(),
        all_parts.len(),
        map_parts.len()
    );
    for (a, n) in &map_parts {
        let p = parent_of(&mem, &offsets, *a)
            .map(|x| describe(&mem, &offsets, x))
            .unwrap_or_else(|| "?".into());
        println!("  map part {n:?} @ {a:#x}  parent {p}");
    }
    // hrp from a humanoid
    for h in &humanoids {
        if let Some(p) = ptr(&mem, *h + 0x460) {
            let n = datamodel::read_name(&mem, &offsets, p).unwrap_or_default();
            if n == "HumanoidRootPart" {
                hrp = Some(p);
                break;
            }
        }
    }
    println!("  hrp = {hrp:?}");

    // ---- B. Material scan on prim+0..0x300 (u16 in enum set) ----
    println!("\n=== B. Material scan (prim+0..0x300) ===");
    let mut mat_hits: Vec<(u64, String, u64, u16)> = Vec::new(); // (part, name, offset, value)
    for (addr, name) in map_parts.iter().take(8) {
        let Some(prim) = ptr(&mem, *addr + 0x178) else {
            continue;
        };
        let mut found = None;
        for off in (0..0x300u64).step_by(2) {
            if let Some(v) = u16_at(&mem, prim + off) {
                if material_name(v).is_some() {
                    found = Some((off, v));
                    break;
                }
            }
        }
        match found {
            Some((off, v)) => {
                println!(
                    "  {name}: material u16@prim+{off:#x} = {v} -> {}",
                    material_name(v).unwrap()
                );
                mat_hits.push((*addr, name.clone(), off, v));
            }
            None => println!("  {name}: no u16 in Material enum set in 0..0x300"),
        }
    }

    // ---- C. Color scan: BasePart+0x100..0x140 and prim for 3 f32 in [0,1] ----
    println!("\n=== C. Color scan (3 consecutive f32 in [0,1]) ===");
    for (addr, name) in map_parts.iter().take(6) {
        let mut hits = Vec::new();
        // scan the BasePart object itself
        for base in [0u64, 0x178] {
            let start = if base == 0x178 { 0x178 } else { 0x100 };
            let end = if base == 0x178 { 0x1b0 } else { 0x140 };
            let scan_base = *addr + base;
            let mut off = start;
            while off + 12 <= end {
                let ok = [0, 4, 8].iter().all(|d| {
                    f32_at(&mem, scan_base + off + d)
                        .map(|f| (0.0..=1.0).contains(&f))
                        .unwrap_or(false)
                });
                if ok {
                    let v = vec3_at(&mem, scan_base + off).unwrap();
                    hits.push((off, base, v));
                }
                off += 4;
            }
        }
        if hits.is_empty() {
            println!("  {name}: no [0,1] f32 triple found");
        } else {
            for (off, base, v) in &hits {
                let region = if *base == 0x178 { "prim" } else { "instance" };
                println!("  {name}: {region}+{off:#x} = {}", fmt_vec(*v));
            }
        }
    }

    // ---- D. Anchored/CanCollide byte separation ----
    println!("\n=== D. flags byte (prim+0x1be) separation analysis ===");
    let mut flag_groups: Vec<(&str, u8)> = Vec::new();
    if let Some(h) = hrp {
        if let Some(prim) = ptr(&mem, h + 0x178) {
            if let Some(f) = u8_at(&mem, prim + 0x1be) {
                flag_groups.push(("HRP", f));
            }
        }
    }
    for addr in spawns.iter().take(3) {
        if let Some(prim) = ptr(&mem, *addr + 0x178) {
            if let Some(f) = u8_at(&mem, prim + 0x1be) {
                flag_groups.push(("Spawn", f));
            }
        }
    }
    // map parts (anchored static geometry) vs body parts (unanchored, non-colliding? actually body parts collide)
    let mut body_sample = 0;
    for (addr, name) in all_parts.iter() {
        if body_sample >= 4 {
            break;
        }
        if is_body_part(name) {
            if let Some(prim) = ptr(&mem, *addr + 0x178) {
                if let Some(f) = u8_at(&mem, prim + 0x1be) {
                    flag_groups.push(("Body", f));
                    body_sample += 1;
                }
            }
        }
    }
    // map parts: anchored static geometry
    for (addr, _name) in map_parts.iter().take(6) {
        if let Some(prim) = ptr(&mem, *addr + 0x178) {
            if let Some(f) = u8_at(&mem, prim + 0x1be) {
                flag_groups.push(("Map", f));
            }
        }
    }
    for (label, f) in &flag_groups {
        println!(
            "  {label}: {f:#04x}  bits: {} {} {} {} {} {} {} {}",
            f & 1 != 0,
            f & 2 != 0,
            f & 4 != 0,
            f & 8 != 0,
            f & 0x10 != 0,
            f & 0x20 != 0,
            f & 0x40 != 0,
            f & 0x80 != 0
        );
    }
    // Which bit is set for ALL spawns+map but NOT for HRP/body? (Anchored candidate)
    // Which bit is set for HRP/body but NOT for spawns? (CanQuery/CanTouch candidate)
    let spawn_or_map: Vec<u8> = flag_groups
        .iter()
        .filter(|(l, _)| *l == "Spawn" || *l == "Map")
        .map(|(_, f)| *f)
        .collect();
    let non_anchor: Vec<u8> = flag_groups
        .iter()
        .filter(|(l, _)| *l != "Spawn")
        .map(|(_, f)| *f)
        .collect();
    if !spawn_or_map.is_empty() && !non_anchor.is_empty() {
        for bit in 0..8 {
            let all_spawn = spawn_or_map.iter().all(|f| f & (1 << bit) != 0);
            let no_other = non_anchor.iter().all(|f| f & (1 << bit) == 0);
            if all_spawn && no_other {
                println!("  bit{bit}: set on ALL spawns, clear on others -> Anchored candidate");
            }
            let all_other = non_anchor.iter().all(|f| f & (1 << bit) != 0);
            let no_spawn = spawn_or_map.iter().all(|f| f & (1 << bit) == 0);
            if all_other && no_spawn {
                println!("  bit{bit}: set on others, clear on spawns -> non-Anchored marker");
            }
        }
    }
    // full hexdump of flags region on one map part for eyeballing
    if let Some((addr, name)) = map_parts.first() {
        if let Some(prim) = ptr(&mem, *addr + 0x178) {
            println!(
                "  {name} prim 0x1a8..0x1d0:\n{}",
                hexdump(&mem, prim + 0x1a8, 0x28)
            );
        }
    }

    // ---- E. Humanoid.Team: wide pointer scan ----
    println!("\n=== E. Humanoid.Team wide scan ===");
    let mut team_addrs: Vec<u64> = Vec::new();
    if let Some(ws) = workspace {
        datamodel::search(&mem, &offsets, ws, 400_000, &mut |class, _name, addr| {
            if class == "Team" && team_addrs.len() < 8 {
                team_addrs.push(addr);
            }
            false
        })
        .expect("search teams");
    }
    let team_set: std::collections::HashSet<u64> = team_addrs.iter().copied().collect();
    println!("  teams = {}", team_addrs.len());
    let scan_wide = |obj: u64, label: &str| {
        for off in (0..0x1000u64).step_by(8) {
            if let Ok(v) = mem.read_u64(obj + off) {
                if !(0x1000..0x0001_0000_0000_0000).contains(&v) {
                    continue;
                }
                let hit = team_set.contains(&v)
                    || team_set.contains(&(v & !0xF))
                    || team_set.contains(&(v & !0xFF))
                    || team_set.contains(&(v & !0x3))
                    || team_set.contains(&(v & !0x1));
                if hit {
                    let t = team_set
                        .iter()
                        .find(|t| {
                            **t == v
                                || (*t & !0xF) == v
                                || (*t & !0xFF) == v
                                || (*t & !3) == v
                                || (*t & !1) == v
                        })
                        .copied()
                        .unwrap_or(v);
                    let tn = datamodel::read_name(&mem, &offsets, t).unwrap_or_default();
                    println!("  {label} +{off:#x} = {v:#x} -> Team {tn:?}");
                }
            }
        }
    };
    for h in humanoids.iter().take(3) {
        scan_wide(*h, &format!("Humanoid {:?}", describe(&mem, &offsets, *h)));
    }
    // also scan the humanoid's parent (the character model) in case Team lives there
    if let Some(h) = humanoids.first() {
        if let Some(m) = parent_of(&mem, &offsets, *h) {
            scan_wide(m, &format!("ParentModel {:?}", describe(&mem, &offsets, m)));
        }
    }

    // ---- F. ClockTime: Lighting+0xb0..0x130, f32 in [0,24) ----
    println!("\n=== F. ClockTime / ETI in Lighting ===");
    if let Some(l) = lighting {
        for off in (0xa0u64..0x140).step_by(4) {
            if let Some(v) = f32_at(&mem, l + off) {
                if v.is_finite() && (0.0..24.0).contains(&v) {
                    println!("  f32@+{off:#x} = {v} (in [0,24))");
                }
            }
        }
        println!(
            "  hexdump Lighting 0xa0..0x140:\n{}",
            hexdump(&mem, l + 0xa0, 0xa0)
        );
    }

    // ---- G. Archivable / RobloxLocked: Instance+0x78 region ----
    println!("\n=== G. Capabilities/flags for Archivable & RobloxLocked ===");
    // sample a few instances: a Folder (archivable), Workspace (RobloxLocked?), a Part
    let mut inst_samples: Vec<(&str, u64)> = Vec::new();
    datamodel::search(&mem, &offsets, dm, 500_000, &mut |class, _name, addr| {
        if class == "Folder" && inst_samples.iter().filter(|(c, _)| *c == "Folder").count() < 2 {
            inst_samples.push(("Folder", addr));
        }
        if class == "Workspace"
            && inst_samples
                .iter()
                .filter(|(c, _)| *c == "Workspace")
                .count()
                < 1
        {
            inst_samples.push(("Workspace", addr));
        }
        if class == "Part" && inst_samples.iter().filter(|(c, _)| *c == "Part").count() < 2 {
            inst_samples.push(("Part", addr));
        }
        false
    })
    .expect("search inst");
    for (label, addr) in &inst_samples {
        println!("  {label} {addr:#x}:");
        println!("    0x70..0x90:\n{}", hexdump(&mem, *addr + 0x70, 0x20));
        if let Some(c) = u64_at_safe(&mem, *addr + 0x78) {
            println!("    +0x78 u64 = {c:#x}");
        }
    }

    println!("\ndone.");
}

fn u64_at_safe(mem: &Memory, addr: u64) -> Option<u64> {
    mem.read_u64(addr).ok()
}
