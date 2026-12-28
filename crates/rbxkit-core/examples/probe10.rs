//! Probe 10: close the remaining M1 research gaps (run against Arsenal, game #2).
//!
//! Each check has an oracle; anything unverifiable is reported so it can become
//! `supported: false` later. Checks:
//!   1. Game identification (placeId / gameId, player count, Teams service).
//!   2. Material u16@prim+0x24e ∈ enum set (≥2 parts).
//!   3. Flags u8@prim+0x1be bits — Anchored oracle: static map parts vs HRP.
//!   4. Position f32×3@prim+0xD4 sanity on HRP (near camera).
//!   5. ClockTime + EnvironmentalThresholdIllumination static scan + delta check.
//!   6. CFrameValue orthonormal@0xA0 + f32×3@0xC4 (≥2 instances).
//!   7. HumanoidRootPart pointer: hum+0x460 vs theo 0x468.
//!   8. LocalPlayer via CameraSubject→Humanoid→Parent→Model→Player.Character match.
//!   9. World@[ws+0x430]: class + Gravity/FPDH double-read; what [ws+0x3f8] holds.
//!  10. Player User subobject masked-pointer retry.
//!  11. Capabilities@0x78 bit variance (Archivable / RobloxLocked lead).
//!  12. DoubleValue / BrickColorValue presence + layout.
//!  13. Arsenal team checks: Player.Team@0x2e0, Humanoid.Team pointer scan,
//!      Team.TeamColor@0xa0 decode, Player.TeamColor@0x3ec.
//!  14. Camera: CameraType u32@0x120 decode + FieldOfView f32@0x128.
//!
//! Run: `cargo run -p rbxkit-core --example probe10`

use std::collections::HashMap;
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

/// Check whether a 3x3 matrix at `addr` (rows at +0, +12, +24) is orthonormal.
fn ortho_ok(mem: &Memory, addr: u64) -> Option<(f32, f32, f32)> {
    let rows = [
        vec3_at(mem, addr)?,
        vec3_at(mem, addr + 12)?,
        vec3_at(mem, addr + 24)?,
    ];
    let lens: Vec<f32> = rows
        .iter()
        .map(|r| (r[0] * r[0] + r[1] * r[1] + r[2] * r[2]).sqrt())
        .collect();
    let dot = |a: [f32; 3], b: [f32; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let d01 = dot(rows[0], rows[1]);
    let d02 = dot(rows[0], rows[2]);
    let d12 = dot(rows[1], rows[2]);
    let ok = lens.iter().all(|l| (0.999..1.001).contains(l))
        && d01.abs() < 0.01
        && d02.abs() < 0.01
        && d12.abs() < 0.01;
    ok.then_some((d01, d02, d12))
}

// ---- enums ----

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

    // ---- 1. game identification ----
    let game_id = offsets.game_id.and_then(|o| mem.read_u64(dm + o).ok());
    let place_id = offsets.place_id.and_then(|o| mem.read_u64(dm + o).ok());
    println!("gameId = {game_id:?}  placeId = {place_id:?}");

    // ---- collect targets ----
    let mut parts: Vec<(u64, String)> = Vec::new();
    let mut hrp = None;
    let mut humanoids: Vec<u64> = Vec::new();
    let mut players: Vec<u64> = Vec::new();
    let mut camera = None;
    let mut lighting = None;
    let mut workspace = None;
    let mut teams: Vec<u64> = Vec::new();
    let mut teams_service = None;
    let mut cfvs: Vec<u64> = Vec::new();
    let mut double_values: Vec<u64> = Vec::new();
    let mut brickcolor_values: Vec<u64> = Vec::new();
    let mut cap_instances: Vec<u64> = Vec::new();

    datamodel::search(&mem, &offsets, dm, 400_000, &mut |class, name, addr| {
        match class {
            "Part" | "MeshPart" => {
                if parts.len() < 40 {
                    parts.push((addr, name.to_string()));
                }
                if name == "HumanoidRootPart" && hrp.is_none() {
                    hrp = Some(addr);
                }
            }
            "Humanoid" => {
                if humanoids.len() < 6 {
                    humanoids.push(addr);
                }
            }
            "Player" => {
                if players.len() < 8 {
                    players.push(addr);
                }
            }
            "Camera" => {
                if camera.is_none() {
                    camera = Some(addr);
                }
            }
            "Lighting" => {
                if lighting.is_none() {
                    lighting = Some(addr);
                }
            }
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
            "Teams" => {
                if teams_service.is_none() {
                    teams_service = Some(addr);
                }
            }
            "CFrameValue" => {
                if cfvs.len() < 6 {
                    cfvs.push(addr);
                }
            }
            "DoubleValue" => {
                if double_values.len() < 4 {
                    double_values.push(addr);
                }
            }
            "BrickColorValue" if brickcolor_values.len() < 4 => {
                brickcolor_values.push(addr);
            }
            _ => {}
        }
        if cap_instances.len() < 80 {
            cap_instances.push(addr);
        }
        false
    })
    .expect("search");

    println!(
        "parts={} hrp={hrp:?} humanoids={} players={} camera={camera:?} lighting={lighting:?} workspace={workspace:?} teams={} teamsSvc={teams_service:?} cfvs={} dbl={} bcv={}",
        parts.len(),
        humanoids.len(),
        players.len(),
        teams.len(),
        cfvs.len(),
        double_values.len(),
        brickcolor_values.len()
    );
    if let Some(ts) = teams_service {
        let kids = datamodel::read_children(&mem, &offsets, ts).unwrap_or_default();
        println!("Teams service children = {}", kids.len());
    }

    // ---- 2. Material u16@prim+0x24e ----
    println!("\n=== 2. Material u16@prim+0x24e ∈ enum set ===");
    let mut mat_checked = 0;
    for (addr, name) in &parts {
        let Some(prim) = ptr(&mem, addr + 0x178) else {
            continue;
        };
        match u16_at(&mem, prim + 0x24e) {
            Some(v) => {
                let nm = material_name(v);
                println!(
                    "  {name} @prim+0x24e = {v} -> {}",
                    nm.unwrap_or("? NOT IN SET")
                );
                mat_checked += 1;
                if mat_checked >= 6 {
                    break;
                }
            }
            None => println!("  {name}: prim+0x24e unreadable"),
        }
    }
    if mat_checked == 0 {
        println!("  no readable Material candidates");
    }

    // ---- 3. Flags u8@prim+0x1be ----
    println!("\n=== 3. Flags u8@prim+0x1be (Anchored=0x2 CanCollide=0x8 CanTouch=0x10 CanQuery=0x20) ===");
    if let Some(h) = hrp {
        if let Some(prim) = ptr(&mem, h + 0x178) {
            if let Some(f) = u8_at(&mem, prim + 0x1be) {
                println!(
                    "  HRP prim+0x1be = {f:#04x}  anchored={} collide={} touch={} query={}",
                    f & 2 != 0,
                    f & 8 != 0,
                    f & 0x10 != 0,
                    f & 0x20 != 0
                );
            }
            if let Some(f) = u8_at(&mem, h + 0x1be) {
                println!("  HRP part+0x1be = {f:#04x} (alt location)");
            }
        }
    }
    let mut shown = 0;
    for (addr, name) in &parts {
        if Some(*addr) == hrp || shown >= 10 {
            continue;
        }
        let mut chain = String::new();
        let mut cur = parent_of(&mem, &offsets, *addr);
        for _ in 0..2 {
            match cur {
                Some(p) => {
                    let pn = datamodel::read_name(&mem, &offsets, p).unwrap_or_default();
                    let pc = datamodel::read_class(&mem, &offsets, p).unwrap_or_default();
                    if !chain.is_empty() {
                        chain.push('.');
                    }
                    chain.push_str(&format!("{pn}({pc})"));
                    cur = parent_of(&mem, &offsets, p);
                }
                None => break,
            }
        }
        if let Some(prim) = ptr(&mem, *addr + 0x178) {
            if let Some(f) = u8_at(&mem, prim + 0x1be) {
                println!(
                    "  {name} under {chain} flags={f:#04x} anchored={} collide={}",
                    f & 2 != 0,
                    f & 8 != 0
                );
                shown += 1;
            }
        }
    }

    // ---- 4. Position f32×3@prim+0xD4 on HRP ----
    println!("\n=== 4. Position f32×3@prim+0xD4 (HRP) ===");
    let cam_pos = camera.and_then(|c| vec3_at(&mem, c + 0xE4));
    println!(
        "  camera position = {}",
        cam_pos.map(fmt_vec).unwrap_or_else(|| "?".into())
    );
    if let Some(h) = hrp {
        if let Some(prim) = ptr(&mem, h + 0x178) {
            if let Some(v) = vec3_at(&mem, prim + 0xD4) {
                println!("  HRP position@0xD4 = {}", fmt_vec(v));
                if let Some(cp) = cam_pos {
                    let d2 =
                        (v[0] - cp[0]).powi(2) + (v[1] - cp[1]).powi(2) + (v[2] - cp[2]).powi(2);
                    println!("  dist² to camera = {d2:.1} (plausible if finite & < ~1e6)");
                }
            } else {
                println!("  HRP prim+0xD4 unreadable");
            }
        }
    }

    // ---- 5. ClockTime / ETI static scan ----
    println!("\n=== 5. ClockTime / ETI scan (Lighting+0..0x800) ===");
    if let Some(lit) = lighting {
        let mut f32_cands: Vec<(u64, f32)> = Vec::new();
        let mut f64_cands: Vec<(u64, f64)> = Vec::new();
        for off in (0..0x800u64).step_by(4) {
            if let Some(v) = f32_at(&mem, lit + off) {
                if v.is_finite() && (0.0..24.0).contains(&v) {
                    f32_cands.push((off, v));
                }
            }
        }
        for off in (0..0x800u64).step_by(8) {
            if let Some(v) = f64_at(&mem, lit + off) {
                if v.is_finite() && (0.5..24.0).contains(&v) {
                    f64_cands.push((off, v));
                }
            }
        }
        let fmt32: Vec<String> = f32_cands
            .iter()
            .map(|(o, v)| format!("+{o:#x}={v:.3}"))
            .collect();
        let fmt64: Vec<String> = f64_cands
            .iter()
            .map(|(o, v)| format!("+{o:#x}={v:.3}"))
            .collect();
        println!("  f32 in [0,24): {fmt32:?}");
        println!("  f64 in [0.5,24): {fmt64:?}");
        // snapshot all finite f32 (|v|<1000) for a general delta scan (covers ETI)
        let mut snap: Vec<(u64, f32)> = Vec::new();
        for off in (0..0x800u64).step_by(4) {
            if let Some(v) = f32_at(&mem, lit + off) {
                if v.is_finite() && v.abs() < 1000.0 {
                    snap.push((off, v));
                }
            }
        }
        thread::sleep(Duration::from_secs(3));
        let mut changed = 0;
        for (off, a) in &f32_cands {
            if let Some(b) = f32_at(&mem, lit + *off) {
                if b.is_finite() && (a - b).abs() > 1e-9 {
                    println!("  f32@{off:#x}: {a} -> {b}");
                    changed += 1;
                }
            }
        }
        for (off, a) in &f64_cands {
            if let Some(b) = f64_at(&mem, lit + *off) {
                if b.is_finite() && (a - b).abs() > 1e-9 {
                    println!("  f64@{off:#x}: {a} -> {b}");
                    changed += 1;
                }
            }
        }
        let mut general_changed = 0;
        for (off, a) in &snap {
            if let Some(b) = f32_at(&mem, lit + *off) {
                if b.is_finite() && (a - b).abs() > 1e-9 && (a - b).abs() < 100.0 {
                    general_changed += 1;
                    if general_changed <= 10 {
                        println!("  general f32@{off:#x}: {a} -> {b}");
                    }
                }
            }
        }
        if changed == 0 && general_changed == 0 {
            println!(
                "  nothing changed in 3s (clock frozen; ClockTime/ETI likely supported:false)"
            );
        }
    }

    // ---- 6. CFrameValue ----
    println!("\n=== 6. CFrameValue orthonormal@0xA0 + f32×3@0xC4 ===");
    for (i, a) in cfvs.iter().enumerate() {
        println!("  [{}] {}", describe(&mem, &offsets, *a), i);
        match ortho_ok(&mem, *a + 0xA0) {
            Some((d01, d02, d12)) => {
                println!("    3x3@0xA0 orthonormal (d01={d01:.4} d02={d02:.4} d12={d12:.4})")
            }
            None => println!("    3x3@0xA0 NOT orthonormal"),
        }
        if let Some(v) = vec3_at(&mem, *a + 0xC4) {
            println!("    f32×3@0xC4 = {}", fmt_vec(v));
        }
        if i == 0 {
            println!("{}", hexdump(&mem, *a + 0xA0, 0x40));
        }
    }
    if cfvs.is_empty() {
        println!("  no CFrameValue instances found");
    }

    // ---- 7. HRP pointer: hum+0x460 vs theo 0x468 ----
    println!("\n=== 7. HumanoidRootPart pointer: hum+0x460 vs theo 0x468 ===");
    for h in &humanoids {
        let a = ptr(&mem, *h + 0x460).map(|p| describe(&mem, &offsets, p));
        let b = ptr(&mem, *h + 0x468).map(|p| describe(&mem, &offsets, p));
        println!(
            "  {} : [hum+0x460]={:?} [hum+0x468]={:?}",
            describe(&mem, &offsets, *h),
            a,
            b
        );
    }

    // ---- 8. LocalPlayer via CameraSubject→Character match ----
    println!("\n=== 8. LocalPlayer via CameraSubject→Character match ===");
    if let Some(cam) = camera {
        if let Some(subj) = ptr(&mem, cam + 0xB0) {
            let sc = datamodel::read_class(&mem, &offsets, subj).unwrap_or_default();
            let sn = datamodel::read_name(&mem, &offsets, subj).unwrap_or_default();
            println!("  CameraSubject = {subj:#x} class={sc} name={sn}");
            let char_model = if sc == "Humanoid" {
                parent_of(&mem, &offsets, subj)
            } else {
                None
            };
            println!(
                "  character model (humanoid parent) = {} ",
                char_model
                    .map(|m| describe(&mem, &offsets, m))
                    .unwrap_or_else(|| "?".into())
            );
            for pl in &players {
                let ch = ptr(&mem, *pl + 0x2D0);
                let match_local = char_model.is_some() && ch == char_model;
                let nm = datamodel::read_name(&mem, &offsets, *pl).unwrap_or_default();
                println!(
                    "  Player {nm}: Character={} {}",
                    ch.map(|c| describe(&mem, &offsets, c))
                        .unwrap_or_else(|| "?".into()),
                    if match_local { "<== LOCAL" } else { "" }
                );
            }
        } else {
            println!("  CameraSubject@0xB0 not a pointer");
        }
    }

    // ---- 9. World subobject ----
    println!("\n=== 9. World subobject ===");
    if let Some(ws) = workspace {
        for off in [0x430u64, 0x3f8] {
            match ptr(&mem, ws + off) {
                Some(p) => {
                    let d = describe(&mem, &offsets, p);
                    println!("  [ws+{off:#x}] -> {p:#x} {d}");
                    if off == 0x430 {
                        let class = datamodel::read_class(&mem, &offsets, p).unwrap_or_default();
                        println!("    class == \"World\"? {}", class == "World");
                        let g1 = f32_at(&mem, p + 0x298);
                        let f1 = f32_at(&mem, p + 0x290);
                        thread::sleep(Duration::from_millis(200));
                        let g2 = f32_at(&mem, p + 0x298);
                        let f2 = f32_at(&mem, p + 0x290);
                        println!("    Gravity@+0x298: {g1:?} -> {g2:?}");
                        println!("    FPDH@+0x290: {f1:?} -> {f2:?}");
                    }
                }
                None => println!("  [ws+{off:#x}] = null/not-ptr"),
            }
        }
    }

    // ---- 10. Player User subobject masked retry ----
    println!("\n=== 10. Player User subobject masked retry ===");
    if let Some(pl) = players.first() {
        let userid = mem.read_u64(*pl + 0xB8).ok();
        println!("  {} userId={userid:?}", describe(&mem, &offsets, *pl));
        let raw = mem.read_u64(*pl + 0xA0).ok();
        println!("  [pl+0xA0] raw = {raw:#x?}");
        for mask in [u64::MAX, !1u64, !3u64, !7u64, !0xFu64, !0xFFu64, !0xFFFFu64] {
            let Some(raw) = raw else { break };
            let addr = raw & mask;
            if addr < 0x1000 {
                continue;
            }
            let mut ok_count = 0;
            let mut found_user = None;
            for off in (0..0x40).step_by(8) {
                if let Ok(v) = mem.read_u64(addr + off) {
                    ok_count += 1;
                    if userid == Some(v) {
                        found_user = Some(off);
                    }
                }
            }
            let s = mem.read_string(addr).ok();
            println!(
                "  mask {mask:#x} -> {addr:#x}: readable u64s={ok_count}/8 userId@={found_user:?} string={s:?}"
            );
        }
    }

    // ---- 11. Capabilities@0x78 bit variance ----
    println!(
        "\n=== 11. Capabilities@0x78 bit variance ({} instances) ===",
        cap_instances.len()
    );
    let mut vals: HashMap<u64, usize> = HashMap::new();
    for a in &cap_instances {
        if let Ok(v) = mem.read_u64(*a + 0x78) {
            *vals.entry(v).or_default() += 1;
        }
    }
    let mut pairs: Vec<(u64, usize)> = vals.into_iter().collect();
    pairs.sort_by_key(|(_, n)| std::cmp::Reverse(*n));
    for (v, n) in &pairs {
        println!("  {v:#x} x{n}");
    }
    for bit in 0..64 {
        let set = cap_instances
            .iter()
            .filter(|a| {
                mem.read_u64(**a + 0x78)
                    .map(|v| v & (1u64 << bit) != 0)
                    .unwrap_or(false)
            })
            .count();
        if set > 0 && set < cap_instances.len() {
            println!("  bit {bit}: set in {set}/{}", cap_instances.len());
        }
    }

    // ---- 12. DoubleValue / BrickColorValue ----
    println!("\n=== 12. DoubleValue / BrickColorValue ===");
    for a in &double_values {
        println!("  {} @0xA0:", describe(&mem, &offsets, *a));
        println!("{}", hexdump(&mem, *a + 0xA0, 0x20));
    }
    for a in &brickcolor_values {
        println!("  {} @0xA0:", describe(&mem, &offsets, *a));
        println!("{}", hexdump(&mem, *a + 0xA0, 0x20));
    }
    if double_values.is_empty() {
        println!("  no DoubleValue instances found");
    }
    if brickcolor_values.is_empty() {
        println!("  no BrickColorValue instances found");
    }

    // ---- 13. Arsenal team checks ----
    println!("\n=== 13. Arsenal team checks ===");
    for pl in &players {
        let nm = datamodel::read_name(&mem, &offsets, *pl).unwrap_or_default();
        match ptr(&mem, *pl + 0x2e0) {
            Some(t) => println!(
                "  Player {nm}: Team@0x2e0 -> {}",
                describe(&mem, &offsets, t)
            ),
            None => println!("  Player {nm}: Team@0x2e0 = null"),
        }
        if let Some(tc) = u32_at(&mem, *pl + 0x3ec) {
            println!("    Player.TeamColor u32@0x3ec = {tc}");
        }
        if let Some(tc) = f32_at(&mem, *pl + 0x3ec) {
            println!("    Player.TeamColor f32@0x3ec = {tc}");
        }
    }
    for h in &humanoids {
        println!("  {} Humanoid pointer scan:", describe(&mem, &offsets, *h));
        for off in (0..0x600u64).step_by(8) {
            if let Some(p) = ptr(&mem, *h + off) {
                let c = datamodel::read_class(&mem, &offsets, p).unwrap_or_default();
                if c == "Team" {
                    let n = datamodel::read_name(&mem, &offsets, p).unwrap_or_default();
                    println!("    Team candidate @{off:#x} -> {p:#x} name={n:?}");
                }
            }
        }
    }
    for t in &teams {
        println!("  Team {} :", describe(&mem, &offsets, *t));
        println!("{}", hexdump(&mem, *t + 0x90, 0x30));
        if let Some(v) = vec3_at(&mem, *t + 0xA0) {
            println!("    f32×3@0xA0 = {}", fmt_vec(v));
        }
        if let Some(v) = u32_at(&mem, *t + 0xA0) {
            println!("    u32@0xA0 = {v}");
        }
        if let Some(v) = f32_at(&mem, *t + 0xA0) {
            println!("    f32@0xA0 = {v}");
        }
        if let Ok(v) = mem.read_u64(*t + 0x9c) {
            println!("    Score u64@0x9c = {v}");
        }
        if let Some(v) = u8_at(&mem, *t + 0xa4) {
            println!("    AutoAssignable u8@0xa4 = {v}");
        }
        if let Some(v) = u8_at(&mem, *t + 0xa5) {
            println!("    AutoColorCharacters u8@0xa5 = {v}");
        }
    }

    // ---- 14. Camera ----
    println!("\n=== 14. Camera CameraType@0x120 + FieldOfView@0x128 ===");
    if let Some(cam) = camera {
        if let Some(v) = u32_at(&mem, cam + 0x120) {
            let nm = camera_type_name(v);
            println!(
                "  CameraType u32@0x120 = {v} -> {}",
                if nm.is_empty() {
                    "unknown (numeric)"
                } else {
                    nm
                }
            );
        }
        if let Some(v) = f32_at(&mem, cam + 0x128) {
            println!("  FieldOfView f32@0x128 = {v}");
        }
    }

    println!("\ndone.");
}
