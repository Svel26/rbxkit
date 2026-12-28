//! Probe 18: settle Anchored / CanCollide with hard oracles + hex dumps.
//!
//! Oracles:
//!   - Player.Character subtree parts  => unanchored, CanCollide=true (certain)
//!   - Baseplate / Stark Tower / Tower Spawn / Filler / Map parts => anchored
//!   - Hitbox / Sensor / WebHit / Webbed / Water => CanCollide=false candidates
//!
//! Also:
//!   - full hex dump prim+0x1a0..0x1e0 for curated parts (flag vs pointer check)
//!   - mechanical bit separation char-vs-struct (Anchored) and char-vs-specials
//!   - FPDH region mapping (f32 scan of World+0x278..0x2b0)
//!   - diagnostics for probe17's char_parts/census mismatch
//!
//! Run: `cargo run -p rbxkit-core --example probe18 -- <pid>`

use rbxkit_core::attach::Attachment;
use rbxkit_core::datamodel;
use rbxkit_core::memory::{MemReader, Memory};
use rbxkit_core::offsets::Offsets;
use std::collections::HashSet;

fn u8_at(mem: &Memory, addr: u64) -> Option<u8> {
    let mut b = [0u8; 1];
    mem.read_bytes(addr, &mut b).ok()?;
    Some(b[0])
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
    ptr(mem, addr + offsets.parent.unwrap_or(0x60))
}
fn name_of(mem: &Memory, offsets: &Offsets, addr: u64) -> String {
    datamodel::read_name(mem, offsets, addr).unwrap_or_default()
}
fn sig_of(mem: &Memory, part: u64) -> [u8; 4] {
    let p = ptr(mem, part + 0x178);
    [
        p.and_then(|q| u8_at(mem, q + 0x1b0)).unwrap_or(0xff),
        p.and_then(|q| u8_at(mem, q + 0x1bd)).unwrap_or(0xff),
        p.and_then(|q| u8_at(mem, q + 0x1be)).unwrap_or(0xff),
        p.and_then(|q| u8_at(mem, q + 0x1ce)).unwrap_or(0xff),
    ]
}
fn hexdump(mem: &Memory, base: u64, lo: u64, hi: u64) -> String {
    (lo..hi)
        .map(|o| format!("{:02x}", u8_at(mem, base + o).unwrap_or(0xff)))
        .collect::<Vec<_>>()
        .join(" ")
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

    let mut ws = None;
    datamodel::search(&mem, &offsets, dm, 500_000, &mut |class, _n, addr| {
        if class == "Workspace" && ws.is_none() {
            ws = Some(addr);
        }
        false
    })
    .expect("ws");
    let ws = ws.unwrap();

    // ---- 1. player character parts (hard unanchored + cancollide oracle)
    let mut players: Vec<u64> = Vec::new();
    datamodel::search(&mem, &offsets, dm, 500_000, &mut |class, _n, addr| {
        if class == "Player" && players.len() < 8 {
            players.push(addr);
        }
        false
    })
    .ok();
    let mut char_parts: Vec<(String, u64)> = Vec::new(); // (player/name, addr)
    for pl in &players {
        let pname = name_of(&mem, &offsets, *pl);
        if let Some(chr) = ptr(&mem, *pl + 0x2d0) {
            datamodel::search(&mem, &offsets, chr, 50_000, &mut |class, name, addr| {
                if (class == "Part" || class == "MeshPart") && char_parts.len() < 200 {
                    char_parts.push((format!("{pname}/{name}"), addr));
                }
                false
            })
            .ok();
        }
    }
    println!(
        "players = {}  char_parts = {}",
        players.len(),
        char_parts.len()
    );

    // ---- 2. structure parts (hard anchored oracle)
    let mut struct_parts: Vec<(String, u64)> = Vec::new();
    datamodel::search(&mem, &offsets, ws, 500_000, &mut |class, name, addr| {
        if (class == "Part" || class == "MeshPart") && struct_parts.len() < 300 {
            let interesting = matches!(name, "Baseplate" | "Tower Spawn" | "Filler" | "baseplate");
            if interesting {
                struct_parts.push((name.to_string(), addr));
            }
        }
        false
    })
    .ok();
    // add a few Stark Tower / Map parts via path walk
    let mut extra: Vec<(String, u64)> = Vec::new();
    datamodel::search(&mem, &offsets, ws, 500_000, &mut |class, name, addr| {
        if (class == "Part" || class == "MeshPart") && extra.len() < 60 {
            // walk up to 4 ancestors; if any is "Stark Tower" or "Map" -> structure
            let mut cur = addr;
            let mut hit = false;
            for _ in 0..4 {
                match parent_of(&mem, &offsets, cur) {
                    Some(p) => {
                        let pn = name_of(&mem, &offsets, p);
                        if pn == "Stark Tower" || pn == "Map" {
                            hit = true;
                            break;
                        }
                        cur = p;
                    }
                    None => break,
                }
            }
            if hit {
                extra.push((name.to_string(), addr));
            }
        }
        false
    })
    .ok();
    struct_parts.extend(extra);
    println!("struct_parts = {}", struct_parts.len());

    // ---- 3. specials (CanCollide=false candidates)
    let wanted = [
        "Hitbox", "Sensor", "WebHit", "Webbed", "Water", "Plane", "Banner", "BoltPart",
    ];
    let mut specials: Vec<(String, u64)> = Vec::new();
    datamodel::search(&mem, &offsets, ws, 500_000, &mut |class, name, addr| {
        if (class == "Part" || class == "MeshPart")
            && wanted.contains(&name)
            && !specials.iter().any(|(n, _)| n == name)
        {
            specials.push((name.to_string(), addr));
        }
        false
    })
    .ok();
    println!(
        "specials = {:?}",
        specials.iter().map(|(n, _)| n).collect::<Vec<_>>()
    );

    // ---- 4. hex dumps prim+0x1a0..0x1e0
    println!("\n=== 1. hexdump prim+0x1a0..0x1e0 (64 bytes) ===");
    let mut dump_list: Vec<(String, u64)> = Vec::new();
    for (n, a) in struct_parts.iter().take(3) {
        dump_list.push((format!("STRUCT/{n}"), *a));
    }
    for (n, a) in specials.iter() {
        dump_list.push((format!("SPECIAL/{n}"), *a));
    }
    for (n, a) in char_parts.iter() {
        let short = n.rsplit('/').next().unwrap_or("?");
        if matches!(
            short,
            "Head" | "HumanoidRootPart" | "UpperTorso" | "LeftHand" | "RightFoot"
        ) {
            dump_list.push((format!("CHAR/{n}"), *a));
        }
    }
    for (label, addr) in dump_list.iter().take(20) {
        let Some(p) = ptr(&mem, *addr + 0x178) else {
            println!("  {label}: no prim");
            continue;
        };
        println!(
            "  {:38} prim={p:#x}\n    {}",
            label,
            hexdump(&mem, p, 0x1a0, 0x1e0)
        );
    }

    // ---- 5. char part signature table (all of them, compact)
    println!("\n=== 2. char part signatures (0x1b0/0x1bd/0x1be/0x1ce) ===");
    let mut sig_count: std::collections::BTreeMap<[u8; 4], usize> = Default::default();
    for (_, a) in char_parts.iter() {
        *sig_count.entry(sig_of(&mem, *a)).or_default() += 1;
    }
    for (sig, n) in sig_count.iter() {
        println!(
            "  {:02x} {:02x} {:02x} {:02x}  n={}",
            sig[0], sig[1], sig[2], sig[3], n
        );
    }
    println!("  struct signature table:");
    let mut s_sig: std::collections::BTreeMap<[u8; 4], usize> = Default::default();
    for (_, a) in struct_parts.iter() {
        *s_sig.entry(sig_of(&mem, *a)).or_default() += 1;
    }
    for (sig, n) in s_sig.iter().take(12) {
        println!(
            "  {:02x} {:02x} {:02x} {:02x}  n={}",
            sig[0], sig[1], sig[2], sig[3], n
        );
    }

    // ---- 6. bit separation: char (unanchored, collide) vs struct (anchored)
    println!("\n=== 3. bit separation char vs struct ===");
    let char_addrs: Vec<u64> = char_parts.iter().map(|(_, a)| *a).collect();
    let struct_addrs: Vec<u64> = struct_parts.iter().map(|(_, a)| *a).collect();
    for (region, is_prim, lo, hi) in [
        ("prim", true, 0x140u64, 0x200),
        ("inst", false, 0x100, 0x160),
    ] {
        for off in lo..hi {
            for bit in 0..8 {
                let get = |a: &u64| -> u8 {
                    let base = if is_prim {
                        ptr(&mem, *a + 0x178).unwrap_or(0)
                    } else {
                        *a
                    };
                    if base == 0 {
                        return 0xff;
                    }
                    u8_at(&mem, base + off).unwrap_or(0xff)
                };
                let cb: HashSet<u8> = char_addrs.iter().map(get).map(|b| (b >> bit) & 1).collect();
                let sb: HashSet<u8> = struct_addrs
                    .iter()
                    .map(get)
                    .map(|b| (b >> bit) & 1)
                    .collect();
                if cb.len() == 1 && sb.len() == 1 && cb.iter().next() != sb.iter().next() {
                    println!(
                        "  {region}+{off:#05x} bit{bit}: char={} struct={}",
                        cb.iter().next().unwrap(),
                        sb.iter().next().unwrap()
                    );
                }
            }
        }
    }

    // ---- 7. bit separation: char (collide) vs collide-false candidates
    println!("\n=== 4. bit separation char vs Hitbox/Sensor/WebHit/Webbed/Water ===");
    let nc_names = ["Hitbox", "Sensor", "WebHit", "Webbed", "Water"];
    let nc_addrs: Vec<u64> = specials
        .iter()
        .filter(|(n, _)| nc_names.contains(&n.as_str()))
        .map(|(_, a)| *a)
        .collect();
    println!("  nc parts = {}", nc_addrs.len());
    if !nc_addrs.is_empty() {
        for (region, is_prim, lo, hi) in [
            ("prim", true, 0x140u64, 0x200),
            ("inst", false, 0x100, 0x160),
        ] {
            for off in lo..hi {
                for bit in 0..8 {
                    let get = |a: &u64| -> u8 {
                        let base = if is_prim {
                            ptr(&mem, *a + 0x178).unwrap_or(0)
                        } else {
                            *a
                        };
                        if base == 0 {
                            return 0xff;
                        }
                        u8_at(&mem, base + off).unwrap_or(0xff)
                    };
                    let cb: HashSet<u8> =
                        char_addrs.iter().map(get).map(|b| (b >> bit) & 1).collect();
                    let nb: HashSet<u8> =
                        nc_addrs.iter().map(get).map(|b| (b >> bit) & 1).collect();
                    if cb.len() == 1 && nb.len() == 1 && cb.iter().next() != nb.iter().next() {
                        println!(
                            "  {region}+{off:#05x} bit{bit}: char={} noncollide={}",
                            cb.iter().next().unwrap(),
                            nb.iter().next().unwrap()
                        );
                    }
                }
            }
        }
    }

    // ---- 8. FPDH region mapping
    println!("\n=== 5. World FPDH region (f32) ===");
    if let Some(w) = ptr(&mem, ws + 0x430) {
        for off in (0x278u64..0x2b0).step_by(4) {
            println!("  World+{off:#05x} f32 = {:?}", f32_at(&mem, w + off));
        }
    }

    // ---- 9. probe17 mismatch diagnostics
    println!("\n=== 6. humanoid diagnostics ===");
    let mut hums: Vec<u64> = Vec::new();
    datamodel::search(&mem, &offsets, dm, 500_000, &mut |class, _n, addr| {
        if class == "Humanoid" && hums.len() < 6 {
            hums.push(addr);
        }
        false
    })
    .ok();
    let char_set: HashSet<u64> = char_addrs.into_iter().collect();
    for h in hums.iter().take(6) {
        let model = parent_of(&mem, &offsets, *h).unwrap_or(0);
        let mname = name_of(&mem, &offsets, model);
        let mut first_part = None;
        datamodel::search(&mem, &offsets, model, 20_000, &mut |class, name, addr| {
            if (class == "Part" || class == "MeshPart") && first_part.is_none() {
                first_part = Some((name.to_string(), addr));
            }
            false
        })
        .ok();
        let in_player_chars = first_part
            .as_ref()
            .map(|(_, a)| char_set.contains(a))
            .unwrap_or(false);
        println!(
            "  humanoid {h:#x} parent={mname:?} first_part={:?} in_player_chars={in_player_chars}",
            first_part
        );
    }

    println!("\ndone.");
}
