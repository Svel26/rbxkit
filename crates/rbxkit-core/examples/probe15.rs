//! Probe 15: final M1 gap closure — Anchored (XOR bit scan, Spawn vs HRP),
//! Color (byte-level Color3uint8 differential), raw flag hexdumps.
//!
//! Run: `cargo run -p rbxkit-core --example probe15`

use rbxkit_core::attach::Attachment;
use rbxkit_core::datamodel;
use rbxkit_core::memory::{MemReader, Memory};
use rbxkit_core::offsets::Offsets;

fn u8_at(mem: &Memory, addr: u64) -> Option<u8> {
    let mut b = [0u8; 1];
    mem.read_bytes(addr, &mut b).ok()?;
    Some(b[0])
}
fn ptr(mem: &Memory, addr: u64) -> Option<u64> {
    let v = mem.read_u64(addr).ok()?;
    if (0x1000..0x0001_0000_0000_0000).contains(&v) {
        Some(v)
    } else {
        None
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

    // collect: hrp, spawn, weapon templates
    let mut hrp = None;
    let mut spawn = None;
    let mut wpn: Vec<(String, u64)> = Vec::new();
    datamodel::search(&mem, &offsets, dm, 500_000, &mut |class, _name, addr| {
        match class {
            "Humanoid" => {
                if hrp.is_none() {
                    if let Some(p) = ptr(&mem, addr + 0x460) {
                        let n = datamodel::read_name(&mem, &offsets, p).unwrap_or_default();
                        if n == "HumanoidRootPart" {
                            hrp = Some(p);
                        }
                    }
                }
            }
            "SpawnLocation" => {
                if spawn.is_none() {
                    spawn = Some(addr);
                }
            }
            "ReplicatedStorage" => {}
            _ => {}
        }
        false
    })
    .expect("search");

    let mut replicated_storage = None;
    datamodel::search(&mem, &offsets, dm, 500_000, &mut |class, _name, addr| {
        if class == "ReplicatedStorage" && replicated_storage.is_none() {
            replicated_storage = Some(addr);
        }
        false
    })
    .expect("search rs");
    if let Some(rs) = replicated_storage {
        datamodel::search(&mem, &offsets, rs, 200_000, &mut |class, name, addr| {
            if (class == "Part" || class == "MeshPart") && wpn.len() < 8 {
                wpn.push((name.to_string(), addr));
            }
            false
        })
        .expect("search rs parts");
    }

    let (Some(sp), Some(hr)) = (spawn, hrp) else {
        println!("missing spawn/hrp");
        return;
    };
    let sp_prim = ptr(&mem, sp + 0x178).unwrap_or(0);
    let hr_prim = ptr(&mem, hr + 0x178).unwrap_or(0);
    println!("spawn={sp:#x} (prim {sp_prim:#x})  hrp={hr:#x} (prim {hr_prim:#x})");

    // ---- 1. XOR single-bit scan: Spawn vs HRP (instance + prim, 0..0x400) ----
    println!("\n=== 1. XOR single-bit differences (Spawn vs HRP) ===");
    for (region, a, b) in [("inst", sp, hr), ("prim", sp_prim, hr_prim)] {
        if a == 0 || b == 0 {
            continue;
        }
        let mut ab = [0u8; 0x400];
        let mut bb = [0u8; 0x400];
        if mem.read_bytes(a, &mut ab).is_err() || mem.read_bytes(b, &mut bb).is_err() {
            continue;
        }
        for i in 0..0x400 {
            let x = ab[i] ^ bb[i];
            if x != 0 && x.is_power_of_two() {
                let bit = x.trailing_zeros();
                println!(
                    "  {region}+{i:#05x}: bit{bit}  spawn={:02x} hrp={:02x}",
                    ab[i], bb[i]
                );
            }
        }
    }

    // ---- 2. Raw hexdumps of the flag regions ----
    println!("\n=== 2. Hexdumps ===");
    let dump = |label: &str, base: u64, start: u64, len: usize| {
        if base == 0 {
            return;
        }
        let mut buf = vec![0u8; len];
        if mem.read_bytes(base + start, &mut buf).is_ok() {
            let rows: Vec<String> = buf
                .chunks(16)
                .map(|r| {
                    r.iter()
                        .map(|b| format!("{b:02x}"))
                        .collect::<Vec<_>>()
                        .join(" ")
                })
                .collect();
            println!(
                "  {label} [{start:#x}..{:x}]:\n    {}",
                start + len as u64,
                rows.join("\n    ")
            );
        }
    };
    for (label, base) in [
        ("HRP inst", hr),
        ("HRP prim", hr_prim),
        ("SPAWN inst", sp),
        ("SPAWN prim", sp_prim),
    ] {
        dump(label, base, 0x100, 0x100);
    }
    if let Some((wn, wa)) = wpn.first() {
        if let Some(wp) = ptr(&mem, *wa + 0x178) {
            dump(&format!("WPN({wn}) prim"), wp, 0x100, 0x100);
        }
    }

    // ---- 3. Color3uint8 byte-level differential scan ----
    // Sample: weapon templates + HRP + spawn. For each 3-byte window in
    // inst/prim 0..0x400, check the triples vary across parts.
    println!("\n=== 3. Color3uint8 differential scan ===");
    let mut sample: Vec<(String, u64)> = Vec::new();
    for (wn, wa) in wpn.iter().take(5) {
        sample.push((format!("WPN/{wn}"), *wa));
    }
    sample.push(("HRP".into(), hr));
    sample.push(("SPAWN".into(), sp));

    let mut best: Vec<(String, u64, bool)> = Vec::new();
    for (region, is_prim) in [("inst", false), ("prim", true)] {
        for off in (0..0x400u64).step_by(1) {
            let mut triples: Vec<[u8; 3]> = Vec::new();
            let mut all_same = true;
            let mut first: Option<[u8; 3]> = None;
            for (_l, addr) in &sample {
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
                if let Some(f) = first {
                    if f != t {
                        all_same = false;
                    }
                } else {
                    first = Some(t);
                }
                triples.push(t);
            }
            if triples.len() >= sample.len() && !all_same {
                // keep only if at least one component is strictly in (0,255)
                // and not all bytes are 0/255 (avoids constant fields)
                let varied = triples.iter().any(|t| t[0] != t[1] || t[1] != t[2]);
                if varied {
                    best.push((region.into(), off, is_prim));
                }
            }
        }
    }
    // dedupe: report only offsets whose triples look color-like (not all 0)
    for (region, off, is_prim) in best.iter().take(40) {
        let mut vals = Vec::new();
        for (l, addr) in &sample {
            let base = if *is_prim {
                ptr(&mem, *addr + 0x178).unwrap_or(0)
            } else {
                *addr
            };
            if base == 0 {
                continue;
            }
            let t = [
                u8_at(&mem, base + *off).unwrap_or(255),
                u8_at(&mem, base + *off + 1).unwrap_or(255),
                u8_at(&mem, base + *off + 2).unwrap_or(255),
            ];
            vals.push(format!("{l}=({},{},{})", t[0], t[1], t[2]));
        }
        println!("  {region}+{off:#x}: {}", vals.join("  "));
    }
    println!("  total candidates = {}", best.len());

    println!("\ndone.");
}
