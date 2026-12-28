//! Probe 17: settle the last M1 gaps (Color / Anchored / CanCollide) using
//! Super Hero Tycoon's mixed part population as the oracle:
//!   - character body parts        => unanchored, CanCollide=true
//!   - Stark Tower / Baseplate / Map parts => anchored (static structure)
//!   - everything else             => dynamic candidates (position test)
//!
//! Method:
//!   1. Census every Part/MeshPart under Workspace; tag character vs structure.
//!   2. Group parts by flag signature (prim+0x1b0/0x1bd/0x1be/0x1ce) and by
//!      Color3 u8x3 (inst+0x11C) to confirm the color layout on real variety.
//!   3. Automated bit-separation: for every bit in prim+0x140..0x200 and
//!      inst+0x100..0x160, report bits that are constant across all character
//!      parts and constant (but different) across all structure parts.
//!   4. Position-stability test (2 reads, 1.2s apart): moved => unanchored.
//!   5. Quick re-verification pass on a third game: Player Character/Team/
//!      UserId, Workspace CurrentCamera/DistributedGameTime, World/FPDH,
//!      Humanoid Health, Lighting Brightness.
//!
//! Run: `cargo run -p rbxkit-core --example probe17 -- <pid>`

use rbxkit_core::attach::Attachment;
use rbxkit_core::datamodel;
use rbxkit_core::memory::{MemReader, Memory};
use rbxkit_core::offsets::Offsets;
use std::collections::{BTreeMap, HashSet};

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
fn f64_at(mem: &Memory, addr: u64) -> Option<f64> {
    let mut b = [0u8; 8];
    mem.read_bytes(addr, &mut b).ok()?;
    Some(f64::from_le_bytes(b))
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
    ptr(mem, addr + offsets.parent.unwrap_or(0x60))
}
fn name_of(mem: &Memory, offsets: &Offsets, addr: u64) -> String {
    datamodel::read_name(mem, offsets, addr).unwrap_or_default()
}
fn path_of(mem: &Memory, offsets: &Offsets, addr: u64) -> String {
    let mut parts = Vec::new();
    let mut cur = addr;
    for _ in 0..6 {
        match parent_of(mem, offsets, cur) {
            Some(p) => {
                parts.push(name_of(mem, offsets, p));
                cur = p;
            }
            None => break,
        }
    }
    parts.reverse();
    parts.join("/")
}

struct PartInfo {
    #[allow(dead_code)]
    name: String,
    #[allow(dead_code)]
    path: String,
    addr: u64,
    prim: Option<u64>,
    color: [u8; 3],
    sig: [u8; 4], // prim+0x1b0, +0x1bd, +0x1be, +0x1ce
    #[allow(dead_code)]
    locked: u8,
    #[allow(dead_code)]
    massless: u8,
    #[allow(dead_code)]
    mat: u16,
    is_char: bool,
    is_struct: bool,
}

fn main() {
    let pid: Option<u32> = std::env::args().nth(1).and_then(|a| a.parse().ok());
    let att = Attachment::attach(pid).expect("attach");
    let mem = Memory::new(att.handle());
    let file =
        rbxkit_core::offsets::load(None, &att.client_version).expect("offset file for client");
    let offsets = Offsets::from_file(&file);
    let dm = datamodel::find_data_model(&mem, &offsets, att.module_base).expect("datamodel");
    println!("dm = {dm:#x}  client = {}", att.client_version);

    // ---- 1. character parts: every Part/MeshPart under any Humanoid's model
    let mut hums: Vec<u64> = Vec::new();
    datamodel::search(&mem, &offsets, dm, 500_000, &mut |class, _name, addr| {
        if class == "Humanoid" && hums.len() < 16 {
            hums.push(addr);
        }
        false
    })
    .expect("search humanoids");
    let mut char_parts: HashSet<u64> = HashSet::new();
    for h in &hums {
        if let Some(model) = parent_of(&mem, &offsets, *h) {
            datamodel::search(&mem, &offsets, model, 50_000, &mut |class, _name, addr| {
                if class == "Part" || class == "MeshPart" {
                    char_parts.insert(addr);
                }
                false
            })
            .ok();
        }
    }
    println!(
        "humanoids = {}  char_parts = {}",
        hums.len(),
        char_parts.len()
    );

    // ---- 2. census every part under Workspace
    let mut workspace = None;
    datamodel::search(&mem, &offsets, dm, 500_000, &mut |class, _name, addr| {
        if class == "Workspace" && workspace.is_none() {
            workspace = Some(addr);
        }
        false
    })
    .expect("search workspace");
    let Some(ws) = workspace else {
        println!("no workspace");
        return;
    };

    let mut parts: Vec<PartInfo> = Vec::new();
    datamodel::search(&mem, &offsets, ws, 500_000, &mut |class, name, addr| {
        if (class == "Part" || class == "MeshPart") && parts.len() < 5000 {
            let prim = ptr(&mem, addr + 0x178);
            let color = [
                u8_at(&mem, addr + 0x11c).unwrap_or(255),
                u8_at(&mem, addr + 0x11d).unwrap_or(255),
                u8_at(&mem, addr + 0x11e).unwrap_or(255),
            ];
            let sig = [
                prim.and_then(|p| u8_at(&mem, p + 0x1b0)).unwrap_or(0xff),
                prim.and_then(|p| u8_at(&mem, p + 0x1bd)).unwrap_or(0xff),
                prim.and_then(|p| u8_at(&mem, p + 0x1be)).unwrap_or(0xff),
                prim.and_then(|p| u8_at(&mem, p + 0x1ce)).unwrap_or(0xff),
            ];
            let path = path_of(&mem, &offsets, addr);
            let is_struct = matches!(name, "Baseplate" | "StarkDecal" | "Tower Spawn")
                || path.contains("Stark Tower")
                || path.contains("/Map/")
                || path.starts_with("Map/");
            parts.push(PartInfo {
                name: name.to_string(),
                path,
                addr,
                prim,
                color,
                sig,
                locked: u8_at(&mem, addr + 0x121).unwrap_or(0xff),
                massless: u8_at(&mem, addr + 0x122).unwrap_or(0xff),
                mat: u16_at(&mem, addr + 0x256).unwrap_or(0xffff),
                is_char: char_parts.contains(&addr),
                is_struct,
            });
        }
        false
    })
    .expect("search parts");

    let n_char = parts.iter().filter(|p| p.is_char).count();
    let n_struct = parts.iter().filter(|p| p.is_struct).count();
    println!(
        "parts = {}  (char={} struct={} other={})",
        parts.len(),
        n_char,
        n_struct,
        parts.len() - n_char - n_struct
    );

    // ---- 3. flag-signature grouping
    println!("\n=== 1. flag signature groups (prim+0x1b0/0x1bd/0x1be/0x1ce) ===");
    let mut groups: BTreeMap<[u8; 4], Vec<&PartInfo>> = BTreeMap::new();
    for p in &parts {
        groups.entry(p.sig).or_default().push(p);
    }
    for (sig, members) in &groups {
        let nc = members.iter().filter(|p| p.is_char).count();
        let ns = members.iter().filter(|p| p.is_struct).count();
        let samples: Vec<String> = members
            .iter()
            .take(6)
            .map(|p| {
                format!(
                    "{}{}{}",
                    p.name,
                    if p.is_char { "*" } else { "" },
                    if p.is_struct { "$" } else { "" }
                )
            })
            .collect();
        println!(
            "  {:02x} {:02x} {:02x} {:02x}  n={:<4} char={} struct={}  e.g. {}",
            sig[0],
            sig[1],
            sig[2],
            sig[3],
            members.len(),
            nc,
            ns,
            samples.join(", ")
        );
    }
    println!("  (* = character part, $ = structure part)");

    // ---- 4. color grouping (confirm u8x3 @ inst+0x11C on real variety)
    println!("\n=== 2. Color3 u8x3 @ inst+0x11C variety ===");
    let mut colors: BTreeMap<[u8; 3], Vec<&PartInfo>> = BTreeMap::new();
    for p in &parts {
        colors.entry(p.color).or_default().push(p);
    }
    println!("  distinct colors = {}", colors.len());
    for (c, members) in colors.iter().take(15) {
        let samples: Vec<String> = members.iter().take(4).map(|p| p.name.clone()).collect();
        println!(
            "  ({:3},{:3},{:3})  n={:<4}  e.g. {}",
            c[0],
            c[1],
            c[2],
            members.len(),
            samples.join(", ")
        );
    }

    // ---- 5. bit-separation analysis: char (unanchored) vs struct (anchored)
    println!("\n=== 3. bit separation: constant over chars, constant (differing) over structs ===");
    let chars: Vec<&PartInfo> = parts
        .iter()
        .filter(|p| p.is_char && p.prim.is_some())
        .collect();
    let structs: Vec<&PartInfo> = parts
        .iter()
        .filter(|p| p.is_struct && p.prim.is_some())
        .collect();
    println!("  chars={} structs={}", chars.len(), structs.len());
    if chars.len() >= 3 && structs.len() >= 3 {
        for (region, is_prim, lo, hi) in [
            ("prim", true, 0x140u64, 0x200),
            ("inst", false, 0x100, 0x160),
        ] {
            for off in lo..hi {
                for bit in 0..8 {
                    let cbits: HashSet<u8> = chars
                        .iter()
                        .map(|p| {
                            let a = if is_prim { p.prim.unwrap() } else { p.addr };
                            u8_at(&mem, a + off).unwrap_or(0)
                        })
                        .map(|b| (b >> bit) & 1)
                        .collect();
                    let sbits: HashSet<u8> = structs
                        .iter()
                        .map(|p| {
                            let a = if is_prim { p.prim.unwrap() } else { p.addr };
                            u8_at(&mem, a + off).unwrap_or(0)
                        })
                        .map(|b| (b >> bit) & 1)
                        .collect();
                    if cbits.len() == 1
                        && sbits.len() == 1
                        && cbits.iter().next() != sbits.iter().next()
                    {
                        println!(
                            "  {region}+{off:#05x} bit{bit}: char={} struct={}",
                            cbits.iter().next().unwrap(),
                            sbits.iter().next().unwrap()
                        );
                    }
                }
            }
        }
    }

    // ---- 6. position stability (moved => unanchored)
    println!("\n=== 4. position stability (prim Position@0xD4, 1.2s apart) ===");
    let mut sample: Vec<&PartInfo> = Vec::new();
    // up to 3 character parts, up to 4 interesting non-char parts, up to 3 structs
    for p in parts
        .iter()
        .filter(|p| p.is_char && p.prim.is_some())
        .take(3)
    {
        sample.push(p);
    }
    for p in parts
        .iter()
        .filter(|p| !p.is_char && !p.is_struct && p.prim.is_some())
    {
        if sample.iter().filter(|q| !q.is_char && !q.is_struct).count() >= 7 {
            break;
        }
        if !sample.iter().any(|q| q.addr == p.addr) {
            sample.push(p);
        }
    }
    for p in parts
        .iter()
        .filter(|p| p.is_struct && p.prim.is_some())
        .take(3)
    {
        if !sample.iter().any(|q| q.addr == p.addr) {
            sample.push(p);
        }
    }
    let pos1: Vec<(String, [u8; 4], Option<[f32; 3]>)> = sample
        .iter()
        .map(|p| {
            let pos = p.prim.and_then(|pr| {
                Some([
                    f32_at(&mem, pr + 0xd4)?,
                    f32_at(&mem, pr + 0xd8)?,
                    f32_at(&mem, pr + 0xdc)?,
                ])
            });
            (p.name.clone(), p.sig, pos)
        })
        .collect();
    std::thread::sleep(std::time::Duration::from_millis(1200));
    let mut moved = 0;
    for ((name, sig, pos1), p) in pos1.iter().zip(sample.iter()) {
        let pos2 = p.prim.and_then(|pr| {
            Some([
                f32_at(&mem, pr + 0xd4)?,
                f32_at(&mem, pr + 0xd8)?,
                f32_at(&mem, pr + 0xdc)?,
            ])
        });
        let delta = match (pos1, pos2) {
            (Some(a), Some(b)) => {
                let d = ((a[0] - b[0]).abs() + (a[1] - b[1]).abs() + (a[2] - b[2]).abs()) as f64;
                if d > 0.01 {
                    moved += 1;
                }
                format!("{d:.3}")
            }
            _ => "?".into(),
        };
        println!(
            "  {:24} sig={:02x} {:02x} {:02x} {:02x}  moved_delta={}",
            name, sig[0], sig[1], sig[2], sig[3], delta
        );
    }
    println!("  moved = {moved}/{}", sample.len());

    // ---- 7. quick re-verification pass on this game
    println!("\n=== 5. re-verification (game #3) ===");
    // Players
    let mut players: Vec<u64> = Vec::new();
    datamodel::search(&mem, &offsets, dm, 500_000, &mut |class, _name, addr| {
        if class == "Player" && players.len() < 8 {
            players.push(addr);
        }
        false
    })
    .ok();
    for pl in &players {
        let name = name_of(&mem, &offsets, *pl);
        let uid = mem.read_u64(*pl + 0xb8).unwrap_or(0);
        let chr = ptr(&mem, *pl + 0x2d0).map(|c| {
            format!(
                "class={} name={}",
                datamodel::read_class(&mem, &offsets, c).unwrap_or_default(),
                name_of(&mem, &offsets, c)
            )
        });
        let team = match ptr(&mem, *pl + 0x310) {
            Some(t) => format!(
                "class={} name={}",
                datamodel::read_class(&mem, &offsets, t).unwrap_or_default(),
                name_of(&mem, &offsets, t)
            ),
            None => "null".into(),
        };
        println!(
            "  Player {name}: UserId u64@0xB8={uid}  Character@0x2D0={:?}  Team@0x310={team}",
            chr
        );
    }
    // Workspace
    let cc = ptr(&mem, ws + 0x4d0).map(|c| {
        format!(
            "class={} name={}",
            datamodel::read_class(&mem, &offsets, c).unwrap_or_default(),
            name_of(&mem, &offsets, c)
        )
    });
    let dgt = f64_at(&mem, ws + 0x4f0);
    println!("  Workspace CurrentCamera@0x4D0 = {cc:?}");
    println!("  Workspace DistributedGameTime@0x4F0 = {dgt:?}");
    // World subobject: locate FPDH by scanning for a value in (-600,-400)
    match ptr(&mem, ws + 0x430) {
        Some(w) => {
            let mut hits = Vec::new();
            for off in (0x200u64..0x300).step_by(4) {
                if let Some(v) = f32_at(&mem, w + off) {
                    if (-600.0..-400.0).contains(&v) {
                        hits.push(format!("f32@+{off:#x}={v}"));
                    }
                }
                if let Some(v) = f64_at(&mem, w + off) {
                    if (-600.0..-400.0).contains(&v) {
                        hits.push(format!("f64@+{off:#x}={v}"));
                    }
                }
            }
            println!(
                "  World@[ws+0x430] = {w:#x}  FPDH-scan(-600..-400) = {:?}",
                hits
            );
            println!(
                "  World +0x288..0x2a8 f64: {:?} {:?} {:?}",
                f64_at(&mem, w + 0x288),
                f64_at(&mem, w + 0x290),
                f64_at(&mem, w + 0x298)
            );
        }
        None => println!("  World@[ws+0x430] = null"),
    }
    // Humanoid + Lighting
    if let Some(h) = hums.first() {
        println!(
            "  Humanoid Health@0x184={:?} MaxHealth@0x1A0={:?}",
            f32_at(&mem, *h + 0x184),
            f32_at(&mem, *h + 0x1a0)
        );
    }
    let mut lighting = None;
    datamodel::search(&mem, &offsets, dm, 500_000, &mut |class, _name, addr| {
        if class == "Lighting" && lighting.is_none() {
            lighting = Some(addr);
        }
        false
    })
    .ok();
    if let Some(l) = lighting {
        println!(
            "  Lighting Brightness@0x104 = {:?}",
            f32_at(&mem, l + 0x104)
        );
    }

    println!("\ndone.");
}
