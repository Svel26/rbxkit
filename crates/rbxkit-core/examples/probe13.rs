//! Probe 13: final M1 gap-closer on Arsenal (game #2).
//!
//!   1. Teams: full DataModel search for class "Team" (they live under the
//!      Teams service, NOT under Workspace).
//!   2. Humanoid.Team: scan each humanoid 0..0x1000 for u64 pointers to those
//!      teams (plain + low-bit tag masks).
//!   3. Color: print the raw f32 stream (instance+0xe0..0x140) for diverse
//!      parts — character Head/Torso/Leg (different colors), a real Workspace
//!      map part, and a weapon Handle — to find the varying Color3 triple.
//!   4. Material: confirm u16@prim+0x256 on `feature`/`Bomb` (which hit a
//!      coincidental 256 at 0x160 in probe12) and compare with 0x160.
//!   5. Anchored/CanCollide: real Workspace-rooted parts vs HRP vs Spawn;
//!      hexdump the flags region for a byte-separation oracle.
//!
//! Run: `cargo run -p rbxkit-core --example probe13`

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

/// Print f32 stream from `base+start` to `base+end` (step 4), one line.
fn f32_stream(mem: &Memory, base: u64, start: u64, end: u64) -> String {
    let mut parts = Vec::new();
    let mut off = start;
    while off < end {
        if let Some(v) = f32_at(mem, base + off) {
            parts.push(format!("{off:#x}:{v:.3}"));
        } else {
            parts.push(format!("{off:#x}:?"));
        }
        off += 4;
    }
    parts.join(" ")
}

/// True if `addr`'s ancestor chain reaches `workspace`.
fn under_workspace(mem: &Memory, offsets: &Offsets, addr: u64, workspace: u64) -> bool {
    let mut cur = addr;
    for _ in 0..32 {
        match parent_of(mem, offsets, cur) {
            Some(p) => {
                if p == workspace {
                    return true;
                }
                cur = p;
            }
            None => return false,
        }
    }
    false
}

fn main() {
    let att = Attachment::attach(None).expect("attach");
    let mem = Memory::new(att.handle());
    let file =
        rbxkit_core::offsets::load(None, &att.client_version).expect("offset file for client");
    let offsets = Offsets::from_file(&file);
    let dm = datamodel::find_data_model(&mem, &offsets, att.module_base).expect("datamodel");
    println!("dm = {dm:#x}  client = {}", att.client_version);

    // ---- collect ----
    let mut workspace = None;
    let mut teams: Vec<u64> = Vec::new();
    let mut humanoids: Vec<u64> = Vec::new();
    let mut hrp = None;
    let mut spawns: Vec<u64> = Vec::new();
    let mut all_parts: Vec<(u64, String)> = Vec::new();
    let mut lighting = None;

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
            "Team" => {
                if teams.len() < 8 {
                    teams.push(addr);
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
            "Part" | "MeshPart" if all_parts.len() < 1200 => {
                all_parts.push((addr, name.to_string()));
            }
            _ => {}
        }
        false
    })
    .expect("search");

    println!(
        "workspace={workspace:?} teams={} humanoids={} spawns={} all_parts={}",
        teams.len(),
        humanoids.len(),
        spawns.len(),
        all_parts.len()
    );
    for t in &teams {
        println!("  Team {:?}", describe(&mem, &offsets, *t));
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

    // ---- 2. Humanoid.Team pointer scan (fixed: teams from full dm search) ----
    println!("\n=== 2. Humanoid.Team scan ===");
    let team_set: std::collections::HashSet<u64> = teams.iter().copied().collect();
    for h in humanoids.iter().take(4) {
        let mut hits = 0;
        for off in (0..0x1000u64).step_by(8) {
            if let Ok(v) = mem.read_u64(*h + off) {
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
                    println!(
                        "  Humanoid {:?} +{off:#x} = {v:#x} -> Team {tn:?}",
                        describe(&mem, &offsets, *h)
                    );
                    hits += 1;
                }
            }
        }
        if hits == 0 {
            println!(
                "  Humanoid {:?}: no Team pointer in 0..0x1000",
                describe(&mem, &offsets, *h)
            );
        }
    }

    // ---- 3. Color: f32 streams for diverse parts ----
    println!("\n=== 3. Color f32 streams (instance 0xe0..0x140) ===");
    // character body parts of the first humanoid
    let mut char_parts: Vec<(u64, String)> = Vec::new();
    if let Some(h) = humanoids.first() {
        if let Some(model) = parent_of(&mem, &offsets, *h) {
            datamodel::search(&mem, &offsets, model, 50_000, &mut |class, name, addr| {
                if (class == "Part" || class == "MeshPart") && char_parts.len() < 8 {
                    char_parts.push((addr, name.to_string()));
                }
                false
            })
            .expect("search char");
        }
    }
    for (addr, name) in &char_parts {
        println!("  CHAR {name}: {}", f32_stream(&mem, *addr, 0xe0, 0x140));
    }
    // real workspace-rooted parts
    let mut ws_roots: Vec<(u64, String)> = Vec::new();
    if let Some(ws) = workspace {
        for (addr, name) in all_parts.iter() {
            if ws_roots.len() >= 5 {
                break;
            }
            if under_workspace(&mem, &offsets, *addr, ws) {
                ws_roots.push((*addr, name.clone()));
            }
        }
    }
    println!("  workspace-rooted parts found = {}", ws_roots.len());
    for (addr, name) in &ws_roots {
        println!("  WS {name}: {}", f32_stream(&mem, *addr, 0xe0, 0x140));
    }
    // a weapon Handle (MeshPart named Handle under a weapon Model in ReplicatedStorage)
    for (addr, name) in all_parts.iter() {
        if name == "Handle" || name.starts_with("Handle") {
            println!("  WPN {name}: {}", f32_stream(&mem, *addr, 0xe0, 0x140));
            break;
        }
    }

    // ---- 4. Material confirm on feature/Bomb ----
    println!("\n=== 4. Material u16@prim+0x256 confirm ===");
    for (addr, name) in all_parts.iter() {
        if name == "feature" || name == "Bomb" || name == "Flame" || name == "VRTRACKER" {
            if let Some(prim) = ptr(&mem, *addr + 0x178) {
                let m256 = u16_at(&mem, prim + 0x256);
                let m160 = u16_at(&mem, prim + 0x160);
                let m24e = u16_at(&mem, prim + 0x24e);
                println!("  {name}: 0x256={m256:?}  0x160={m160:?}  0x24e={m24e:?}");
            }
        }
    }

    // ---- 5. Anchored/CanCollide: workspace parts vs HRP vs spawn ----
    println!("\n=== 5. flags@prim+0x1be ===");
    let mut flag_rows: Vec<(String, u64, u8)> = Vec::new();
    if let Some(h) = hrp {
        if let Some(prim) = ptr(&mem, h + 0x178) {
            if let Some(f) = u8_at(&mem, prim + 0x1be) {
                flag_rows.push(("HRP".into(), h, f));
            }
        }
    }
    for s in spawns.iter().take(2) {
        if let Some(prim) = ptr(&mem, *s + 0x178) {
            if let Some(f) = u8_at(&mem, prim + 0x1be) {
                let n = datamodel::read_name(&mem, &offsets, *s).unwrap_or_default();
                flag_rows.push((format!("Spawn({n})"), *s, f));
            }
        }
    }
    for (addr, name) in ws_roots.iter().take(5) {
        if let Some(prim) = ptr(&mem, *addr + 0x178) {
            if let Some(f) = u8_at(&mem, prim + 0x1be) {
                flag_rows.push((format!("WS({name})"), *addr, f));
            }
        }
    }
    for (label, addr, f) in &flag_rows {
        println!(
            "  {label}: {f:#04x}  b0={} b1={} b2={} b3={} b4={} b5={} b6={} b7={}",
            f & 1 != 0,
            f & 2 != 0,
            f & 4 != 0,
            f & 8 != 0,
            f & 0x10 != 0,
            f & 0x20 != 0,
            f & 0x40 != 0,
            f & 0x80 != 0
        );
        let _ = addr;
    }
    // hexdump flags region for one workspace part + HRP
    if let Some(ws) = workspace {
        for (addr, name) in ws_roots.iter().take(2) {
            if let Some(prim) = ptr(&mem, *addr + 0x178) {
                println!(
                    "  WS({name}) prim 0x1b0..0x1d0:\n{}",
                    hexdump(&mem, prim + 0x1b0, 0x20)
                );
            }
        }
        let _ = ws;
    }
    if let Some(h) = hrp {
        if let Some(prim) = ptr(&mem, h + 0x178) {
            println!(
                "  HRP prim 0x1b0..0x1d0:\n{}",
                hexdump(&mem, prim + 0x1b0, 0x20)
            );
        }
    }

    println!("\ndone.");
}
