//! Probe 16: final M1 gap closure against *persistent* oracles only.
//!
//! Arsenal swaps its map every round, so transient map parts are unreliable
//! oracles. This probe uses only the player character (persists across rounds):
//!
//!   1. Flags byte: byte-for-byte table of prim+0x1a0..0x1e0 for HRP
//!      (unanchored, cancollide) vs character body parts, to locate the
//!      Anchored / CanCollide bits without a map-dependent oracle.
//!   2. Color: differential scan over body parts of SEVERAL humanoids
//!      (different players => different skin/shirt colors), for both f32 and
//!      u8 Color3 layouts.
//!
//! Run: `cargo run -p rbxkit-core --example probe16`

use rbxkit_core::attach::Attachment;
use rbxkit_core::datamodel;
use rbxkit_core::memory::{MemReader, Memory};
use rbxkit_core::offsets::Offsets;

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
    let off = offsets.parent.unwrap_or(0x60);
    ptr(mem, addr + off)
}

fn main() {
    // Optional PID argument for multi-instance setups (MRI etc.):
    //   cargo run -p rbxkit-core --example probe16 -- <pid>
    let pid: Option<u32> = std::env::args().nth(1).and_then(|a| a.parse().ok());
    let att = Attachment::attach(pid).expect("attach");
    let mem = Memory::new(att.handle());
    let file =
        rbxkit_core::offsets::load(None, &att.client_version).expect("offset file for client");
    let offsets = Offsets::from_file(&file);
    let dm = datamodel::find_data_model(&mem, &offsets, att.module_base).expect("datamodel");
    println!("dm = {dm:#x}  client = {}", att.client_version);

    // Collect humanoids + their character body parts.
    let mut humanoids: Vec<u64> = Vec::new();
    let mut spawn = None;
    datamodel::search(&mem, &offsets, dm, 500_000, &mut |class, _name, addr| {
        if class == "Humanoid" && humanoids.len() < 8 {
            humanoids.push(addr);
        }
        if class == "SpawnLocation" && spawn.is_none() {
            spawn = Some(addr);
        }
        false
    })
    .expect("search");
    println!("humanoids = {}  spawn = {:?}", humanoids.len(), spawn);

    // For each humanoid, gather its character model's BaseParts.
    let mut char_parts: Vec<(String, u64)> = Vec::new(); // (label, instance addr)
    let mut hrp = None;
    for h in humanoids.iter() {
        let Some(model) = parent_of(&mem, &offsets, *h) else {
            continue;
        };
        // Identify this character by its humanoid owner name (player name).
        let owner = {
            // walk up from model to find a Player-ish label; fallback to index

            datamodel::read_name(&mem, &offsets, model).unwrap_or_default()
        };
        let mut per_char = 0;
        datamodel::search(&mem, &offsets, model, 50_000, &mut |class, name, addr| {
            if class == "Part" || class == "MeshPart" {
                if name == "HumanoidRootPart" && hrp.is_none() {
                    hrp = Some(addr);
                }
                // keep at most 2 parts per character so the color sample spans
                // several players (different skins => real color variation)
                if (name == "Head" || name == "UpperTorso" || name == "Torso")
                    && per_char < 2
                    && char_parts.len() < 60
                {
                    char_parts.push((format!("{owner}/{name}"), addr));
                    per_char += 1;
                }
            }
            false
        })
        .expect("search char");
    }
    println!("char_parts = {}", char_parts.len());
    let Some(hr) = hrp else {
        println!("no HRP");
        return;
    };
    let hr_prim = ptr(&mem, hr + 0x178).unwrap_or(0);
    println!("HRP = {hr:#x} prim = {hr_prim:#x}");

    // ---- 1. Flags byte table: prim+0x1a0..0x1e0 ----
    // Columns: HRP, then up to 6 body parts (Head/Torso/etc).
    println!("\n=== 1. Flags table prim+0x1a0..0x1e0 (SPAWN[anchored] vs HRP vs body parts) ===");
    let mut cols: Vec<(String, u64)> = Vec::new();
    if let Some(sp) = spawn {
        if let Some(p) = ptr(&mem, sp + 0x178) {
            cols.push(("SPAWN".into(), p));
        }
    }
    cols.push(("HRP".into(), hr_prim));
    for (label, addr) in char_parts.iter() {
        if cols.len() >= 8 {
            break;
        }
        // skip duplicates of columns already present
        if let Some(p) = ptr(&mem, *addr + 0x178) {
            if !cols.iter().any(|(_, c)| *c == p) {
                cols.push((label.clone(), p));
            }
        }
    }
    println!(
        "  columns: {}",
        cols.iter()
            .map(|(l, _)| l.clone())
            .collect::<Vec<_>>()
            .join(" | ")
    );
    for off in (0x1a0u64..0x1e0).step_by(1) {
        let vals: Vec<String> = cols
            .iter()
            .map(|(_, p)| match u8_at(&mem, *p + off) {
                Some(b) => format!("{b:02x}"),
                None => "--".into(),
            })
            .collect();
        // only print rows where at least one byte differs
        let uniq: std::collections::HashSet<&String> = vals.iter().collect();
        if uniq.len() > 1 {
            println!("  +{off:#05x}: {}", vals.join(" "));
        }
    }

    // Also the instance flags region inst+0x100..0x140 for HRP vs body parts.
    println!("\n=== 1b. Instance flags table inst+0x100..0x140 ===");
    let mut icols: Vec<(String, u64)> = Vec::new();
    if let Some(sp) = spawn {
        icols.push(("SPAWN".into(), sp));
    }
    icols.push(("HRP".into(), hr));
    for (label, addr) in char_parts.iter() {
        if icols.len() >= 8 {
            break;
        }
        if !icols.iter().any(|(_, c)| *c == *addr) {
            icols.push((label.clone(), *addr));
        }
    }
    for off in (0x100u64..0x140).step_by(1) {
        let vals: Vec<String> = icols
            .iter()
            .map(|(_, a)| match u8_at(&mem, *a + off) {
                Some(b) => format!("{b:02x}"),
                None => "--".into(),
            })
            .collect();
        let uniq: std::collections::HashSet<&String> = vals.iter().collect();
        if uniq.len() > 1 {
            println!("  +{off:#05x}: {}", vals.join(" "));
        }
    }

    // ---- 2. Color differential over body parts of several humanoids ----
    println!("\n=== 2. Color differential (f32 and u8) over body parts ===");
    // Use up to 12 body parts across multiple characters.
    let sample: Vec<(String, u64)> = char_parts.iter().take(12).cloned().collect();
    println!("  sample = {}", sample.len());

    // f32 triple scan: instance 0..0x200, prim 0..0x200
    println!("  -- f32 triples (in [0,1], varying) --");
    let mut f32_hits = 0;
    for (region, is_prim) in [("inst", false), ("prim", true)] {
        for off in (0..0x200u64).step_by(4) {
            let mut triples: Vec<[f32; 3]> = Vec::new();
            for (_, addr) in &sample {
                let base = if is_prim {
                    ptr(&mem, *addr + 0x178).unwrap_or(u64::MAX)
                } else {
                    *addr
                };
                if base == u64::MAX {
                    continue;
                }
                let t = [
                    f32_at(&mem, base + off).unwrap_or(f32::NAN),
                    f32_at(&mem, base + off + 4).unwrap_or(f32::NAN),
                    f32_at(&mem, base + off + 8).unwrap_or(f32::NAN),
                ];
                triples.push(t);
            }
            if triples.len() < sample.len() {
                continue;
            }
            let all_in = triples
                .iter()
                .all(|t| t.iter().all(|f| f.is_finite() && (0.0..=1.0).contains(f)));
            if !all_in {
                continue;
            }
            let all_same = triples.windows(2).all(|w| w[0] == w[1]);
            if all_same {
                continue;
            }
            // require at least one component strictly inside (0.05,0.95) somewhere
            let colorful = triples
                .iter()
                .any(|t| t.iter().any(|f| (0.05..0.95).contains(f)));
            if !colorful {
                continue;
            }
            f32_hits += 1;
            if f32_hits <= 20 {
                let vs: Vec<String> = sample
                    .iter()
                    .zip(triples.iter())
                    .map(|((l, _), t)| {
                        format!(
                            "{}=({:.2},{:.2},{:.2})",
                            l.split('/').next_back().unwrap_or("?"),
                            t[0],
                            t[1],
                            t[2]
                        )
                    })
                    .collect();
                println!("    {region}+{off:#x}: {}", vs.join(" "));
            }
        }
    }
    println!("  f32 hits = {f32_hits}");

    // u8 triple scan: instance 0..0x200, prim 0..0x200
    println!("  -- u8 triples (varying, not all-0/255) --");
    let mut u8_hits = 0;
    for (region, is_prim) in [("inst", false), ("prim", true)] {
        for off in (0..0x200u64).step_by(1) {
            let mut triples: Vec<[u8; 3]> = Vec::new();
            for (_, addr) in &sample {
                let base = if is_prim {
                    ptr(&mem, *addr + 0x178).unwrap_or(u64::MAX)
                } else {
                    *addr
                };
                if base == u64::MAX {
                    continue;
                }
                let t = [
                    u8_at(&mem, base + off).unwrap_or(255),
                    u8_at(&mem, base + off + 1).unwrap_or(255),
                    u8_at(&mem, base + off + 2).unwrap_or(255),
                ];
                triples.push(t);
            }
            if triples.len() < sample.len() {
                continue;
            }
            let all_same = triples.windows(2).all(|w| w[0] == w[1]);
            if all_same {
                continue;
            }
            // skip if every byte is 0 or 255 (constant extremes)
            let all_extreme = triples
                .iter()
                .all(|t| t.iter().all(|b| *b == 0 || *b == 255));
            if all_extreme {
                continue;
            }
            // require at least one mid-tone byte
            let colorful = triples
                .iter()
                .any(|t| t.iter().any(|b| (20..240).contains(b)));
            if !colorful {
                continue;
            }
            u8_hits += 1;
            if u8_hits <= 20 {
                let vs: Vec<String> = sample
                    .iter()
                    .zip(triples.iter())
                    .map(|((l, _), t)| {
                        format!(
                            "{}=({},{},{})",
                            l.split('/').next_back().unwrap_or("?"),
                            t[0],
                            t[1],
                            t[2]
                        )
                    })
                    .collect();
                println!("    {region}+{off:#x}: {}", vs.join(" "));
            }
        }
    }
    println!("  u8 hits = {u8_hits}");

    println!("\ndone.");
}
