//! Probe 11: close the remaining M1 research gaps on Arsenal (game #2).
//!
//!   1. Workspace-rooted parts: Material u16@prim+0x24e + flags u8@prim+0x1be
//!      (Anchored oracle: static map parts vs HRP).
//!   2. Live camera via Workspace.CurrentCamera@0x4d0 (not DFS): CameraType,
//!      FieldOfView, CameraSubject, Position, Rotation. Then LocalPlayer via
//!      CameraSubject -> Humanoid -> Parent -> match Player.Character@0x2d0.
//!   3. Player.Team / Humanoid.Team: scan each object for u64 fields that point
//!      at a known Team address (plain or low-bit tagged).
//!   4. World@[ws+0x430]: hexdump, sample +0x290/+0x298 over time, check for a
//!      duplicate at +0x29c, scan for gravity-like values. FallenPartsDestroyHeight.
//!
//! Run: `cargo run -p rbxkit-core --example probe11`

use std::thread;
use std::time::Duration;

use rbxkit_core::attach::Attachment;
use rbxkit_core::datamodel;
use rbxkit_core::memory::{MemReader, Memory};
use rbxkit_core::offsets::Offsets;

// ---- small readers ----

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

fn u32_at(mem: &Memory, addr: u64) -> Option<u32> {
    let mut b = [0u8; 4];
    mem.read_bytes(addr, &mut b).ok()?;
    Some(u32::from_le_bytes(b))
}

fn f32_at(mem: &Memory, addr: u64) -> Option<f32> {
    let mut b = [0u8; 4];
    mem.read_bytes(addr, &mut b).ok()?;
    Some(f32::from_le_bytes(b))
}

fn f64_at(mem: &Memory, addr: u64) -> Option<f64> {
    let mut b = [0u8; 8];
    mem.read_bytes(addr, &mut b).ok()?;
    Some(f64::from_le_bytes(b))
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

/// Material enum (u16, sparse). Anything not in this set is not a Material.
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

fn camera_type_name(v: u32) -> &'static str {
    match v {
        0 => "Fixed",
        1 => "Attach",
        2 => "Watch",
        3 => "Track",
        4 => "Follow",
        5 => "Custom",
        6 => "Scriptable",
        7 => "Orbital",
        _ => "",
    }
}

fn main() {
    let att = Attachment::attach(None).expect("attach");
    let mem = Memory::new(att.handle());
    let file =
        rbxkit_core::offsets::load(None, &att.client_version).expect("offset file for client");
    let offsets = Offsets::from_file(&file);
    let dm = datamodel::find_data_model(&mem, &offsets, att.module_base).expect("datamodel");
    println!("dm = {dm:#x}  client = {}", att.client_version);

    // ---- collect services / players / teams / humanoids ----
    let mut workspace = None;
    let mut hrp = None;
    let mut teams: Vec<u64> = Vec::new();
    let mut players: Vec<u64> = Vec::new();
    let mut humanoids: Vec<u64> = Vec::new();
    let mut spawns: Vec<(u64, String)> = Vec::new();

    datamodel::search(&mem, &offsets, dm, 400_000, &mut |class, name, addr| {
        match class {
            "Workspace" => {
                if workspace.is_none() {
                    workspace = Some(addr);
                }
            }
            "Team" => {
                if teams.len() < 8 {
                    teams.push(addr);
                }
            }
            "Player" => {
                if players.len() < 10 {
                    players.push(addr);
                }
            }
            "Humanoid" => {
                if humanoids.len() < 8 {
                    humanoids.push(addr);
                }
            }
            "SpawnLocation" if spawns.len() < 4 => {
                spawns.push((addr, name.to_string()));
            }
            _ => {}
        }
        false
    })
    .expect("search");

    println!(
        "workspace={workspace:?} hrp={hrp:?} teams={} players={} humanoids={} spawns={}",
        teams.len(),
        players.len(),
        humanoids.len(),
        spawns.len()
    );

    // ---- 2. live camera via Workspace.CurrentCamera@0x4d0 ----
    println!("\n=== 2. Live camera via CurrentCamera@0x4d0 + LocalPlayer ===");
    let mut current_camera = None;
    if let Some(ws) = workspace {
        current_camera = ptr(&mem, ws + 0x4d0);
        match current_camera {
            Some(c) => println!("  CurrentCamera -> {}", describe(&mem, &offsets, c)),
            None => println!("  CurrentCamera@0x4d0 not a pointer"),
        }
    }
    let cam = current_camera;
    if let Some(c) = cam {
        if let Some(v) = u32_at(&mem, c + 0x120) {
            let nm = camera_type_name(v);
            println!(
                "  CameraType u32@0x120 = {v} -> {}",
                if nm.is_empty() { "unknown" } else { nm }
            );
        }
        if let Some(v) = f32_at(&mem, c + 0x128) {
            println!("  FieldOfView f32@0x128 = {v}");
        }
        if let Some(v) = vec3_at(&mem, c + 0xE4) {
            println!("  Position f32x3@0xE4 = {}", fmt_vec(v));
        }
        if let Some(p) = ptr(&mem, c + 0xB0) {
            println!("  CameraSubject@0xB0 -> {}", describe(&mem, &offsets, p));
            // LocalPlayer: subject -> (if Humanoid) parent -> match Player.Character
            let sc = datamodel::read_class(&mem, &offsets, p).unwrap_or_default();
            let char_model = if sc == "Humanoid" {
                parent_of(&mem, &offsets, p)
            } else {
                None
            };
            println!(
                "  character model = {}",
                char_model
                    .map(|m| describe(&mem, &offsets, m))
                    .unwrap_or_else(|| "?".into())
            );
            for pl in &players {
                let ch = ptr(&mem, *pl + 0x2D0);
                let is_local = char_model.is_some() && ch == char_model;
                let nm = datamodel::read_name(&mem, &offsets, *pl).unwrap_or_default();
                println!(
                    "  Player {nm}: Character={} {}",
                    ch.map(|x| describe(&mem, &offsets, x))
                        .unwrap_or_else(|| "?".into()),
                    if is_local { "<== LOCAL" } else { "" }
                );
            }
        } else {
            println!("  CameraSubject@0xB0 not a pointer");
            // still try to find local player via Player u8@0x118 bitfield
            for pl in &players {
                let nm = datamodel::read_name(&mem, &offsets, *pl).unwrap_or_default();
                if let Some(b) = u8_at(&mem, *pl + 0x118) {
                    println!("  Player {nm}: u8@0x118 = {b:#04x}");
                }
            }
        }
    }

    // ---- 1. Workspace-rooted parts: Material + flags ----
    println!("\n=== 1. Workspace parts: Material@prim+0x24e + flags@prim+0x1be ===");
    let mut ws_parts: Vec<(u64, String)> = Vec::new();
    if let Some(ws) = workspace {
        datamodel::search(&mem, &offsets, ws, 300_000, &mut |class, name, addr| {
            if (class == "Part" || class == "MeshPart") && ws_parts.len() < 30 {
                ws_parts.push((addr, name.to_string()));
            }
            if name == "HumanoidRootPart" && hrp.is_none() {
                hrp = Some(addr);
            }
            false
        })
        .expect("search ws");
    }
    // hrp may already be known from the first search
    if hrp.is_none() {
        for h in &humanoids {
            if let Some(p) = ptr(&mem, *h + 0x460) {
                let n = datamodel::read_name(&mem, &offsets, p).unwrap_or_default();
                if n == "HumanoidRootPart" {
                    hrp = Some(p);
                    break;
                }
            }
        }
    }
    println!("  ws_parts={} hrp={hrp:?}", ws_parts.len());

    // Material + flags on workspace parts
    let mut mat_ok = 0;
    for (addr, name) in ws_parts.iter().take(14) {
        let Some(prim) = ptr(&mem, *addr + 0x178) else {
            continue;
        };
        let mat = u16_at(&mem, prim + 0x24e);
        let fl = u8_at(&mem, prim + 0x1be);
        println!(
            "  {name}: material@0x24e={:?} -> {}  flags@0x1be={}",
            mat,
            mat.and_then(material_name).unwrap_or("? NOT IN SET"),
            fl.map(|f| format!("{f:#04x}"))
                .unwrap_or_else(|| "?".into())
        );
        if mat.map(|m| material_name(m).is_some()).unwrap_or(false) {
            mat_ok += 1;
        }
    }
    println!("  material-in-set count = {mat_ok}");

    // Flags oracle: HRP + spawn locations + hexdump flags region
    println!("\n  --- flags oracle (Anchored bit hunt) ---");
    if let Some(h) = hrp {
        if let Some(prim) = ptr(&mem, h + 0x178) {
            if let Some(f) = u8_at(&mem, prim + 0x1be) {
                println!(
                    "  HRP prim+0x1be = {f:#04x}  b0={} b1(anchored?)={} b2={} b3(collide)={} b4(touch)={} b5(query)={}",
                    f & 1 != 0,
                    f & 2 != 0,
                    f & 4 != 0,
                    f & 8 != 0,
                    f & 0x10 != 0,
                    f & 0x20 != 0
                );
            }
            println!(
                "  HRP prim 0x1a0..0x1e0 hexdump:\n{}",
                hexdump(&mem, prim + 0x1a0, 0x40)
            );
        }
    }
    for (addr, name) in &spawns {
        if let Some(prim) = ptr(&mem, *addr + 0x178) {
            if let Some(f) = u8_at(&mem, prim + 0x1be) {
                println!("  SpawnLocation {name} prim+0x1be = {f:#04x}");
            }
        }
    }
    // For a few ws parts, print the full 0x1b0..0x1d0 region to spot the anchored bit
    for (addr, name) in ws_parts.iter().take(4) {
        if let Some(prim) = ptr(&mem, *addr + 0x178) {
            println!(
                "  {name} prim 0x1b0..0x1d0:\n{}",
                hexdump(&mem, prim + 0x1b0, 0x20)
            );
        }
    }

    // ---- 3. Player.Team / Humanoid.Team via targeted pointer scan ----
    println!("\n=== 3. Team pointer scan (players + humanoids) ===");
    let team_set: std::collections::HashSet<u64> = teams.iter().copied().collect();
    let team_name = |t: u64| datamodel::read_name(&mem, &offsets, t).unwrap_or_default();
    let scan_for_team = |obj: u64, label: &str| {
        let mut hits = 0;
        for off in (0..0x800u64).step_by(8) {
            if let Ok(v) = mem.read_u64(obj + off) {
                if !(0x1000..0x0001_0000_0000_0000).contains(&v) {
                    continue;
                }
                let is_team = team_set.contains(&v)
                    || team_set.contains(&(v & !0xF))
                    || team_set.contains(&(v & !0xFF))
                    || team_set.contains(&(v & !0x3));
                if is_team {
                    let t = team_set
                        .iter()
                        .find(|t| {
                            **t == v || (*t & !0xF) == v || (*t & !0xFF) == v || (*t & !3) == v
                        })
                        .copied()
                        .unwrap_or(v);
                    println!(
                        "  {label} +{off:#x} = {v:#x} -> Team {:?} (name {:?})",
                        t,
                        team_name(t)
                    );
                    hits += 1;
                }
            }
        }
        if hits == 0 {
            println!("  {label}: no Team pointer found in 0..0x800");
        }
    };
    for pl in players.iter().take(4) {
        let nm = datamodel::read_name(&mem, &offsets, *pl).unwrap_or_default();
        scan_for_team(*pl, &format!("Player {nm}"));
    }
    for h in humanoids.iter().take(3) {
        scan_for_team(*h, &format!("Humanoid {:?}", describe(&mem, &offsets, *h)));
    }
    // Also print Player.TeamColor + the team each player's color maps to
    println!("\n  --- Player.TeamColor@0x3ec -> team by color ---");
    for pl in players.iter().take(8) {
        let nm = datamodel::read_name(&mem, &offsets, *pl).unwrap_or_default();
        if let Some(tc) = u32_at(&mem, *pl + 0x3ec) {
            let matching: Vec<String> = teams
                .iter()
                .filter(|t| u32_at(&mem, **t + 0xa0) == Some(tc))
                .map(|t| team_name(*t))
                .collect();
            println!("  Player {nm}: TeamColor={tc} -> teams {matching:?}");
        }
    }

    // ---- 4. World subobject ----
    println!("\n=== 4. World@[ws+0x430] investigation ===");
    if let Some(ws) = workspace {
        if let Some(w) = ptr(&mem, ws + 0x430) {
            println!("  [ws+0x430] -> {} ", describe(&mem, &offsets, w));
            println!("  hexdump world 0x00..0x40:\n{}", hexdump(&mem, w, 0x40));
            // sample +0x290 / +0x298 / +0x29c over time
            for i in 0..3 {
                let a = f32_at(&mem, w + 0x290);
                let b = f32_at(&mem, w + 0x298);
                let c = f32_at(&mem, w + 0x29c);
                println!("  sample{i}: +0x290={a:?} +0x298={b:?} +0x29c={c:?}");
                if i < 2 {
                    thread::sleep(Duration::from_secs(2));
                }
            }
            // scan the whole world object for gravity-like f32 and f64
            println!("  scanning world 0..0x400 for f32 in [-1000,1000] and f64 in [-1000,1000]:");
            for off in (0..0x400u64).step_by(4) {
                if let Some(v) = f32_at(&mem, w + off) {
                    if v.is_finite() && v.abs() <= 1000.0 && v.abs() > 1.0 {
                        println!("    f32@{off:#x} = {v}");
                    }
                }
            }
            for off in (0..0x400u64).step_by(8) {
                if let Some(v) = f64_at(&mem, w + off) {
                    if v.is_finite() && v.abs() <= 1000.0 && v.abs() > 1.0 {
                        println!("    f64@{off:#x} = {v}");
                    }
                }
            }
        } else {
            println!("  [ws+0x430] not a pointer");
        }
    }

    println!("\ndone.");
}
