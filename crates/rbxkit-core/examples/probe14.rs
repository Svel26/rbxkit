//! Probe 14: final M1 research — Color (differential), Humanoid.Team (wide),
//! Anchored/CanCollide byte separation.
//!
//!   1. Color: sample diverse parts (character body parts of 2 humanoids,
//!      ReplicatedStorage weapon templates, SpawnLocation). For every 4-byte
//!      offset in instance 0..0x400 and prim 0..0x400, read the f32 triple
//!      across all parts; keep offsets where a majority of parts have all 3
//!      components in [0,1] AND the triples are not all identical (a Color3
//!      must vary between differently-colored parts).
//!   2. Humanoid.Team: scan humanoid + parent model 0..0x2000 for u64 team
//!      pointers; also check for a u32 field equal to a team's TeamColor.
//!   3. Anchored: scan prim/instance bytes for a byte set on Spawn but clear
//!      on HRP. CanCollide: scan for a byte set on HRP+Spawn but clear on the
//!      weapon templates (or vice versa).
//!
//! Run: `cargo run -p rbxkit-core --example probe14`

use rbxkit_core::attach::Attachment;
use rbxkit_core::datamodel;
use rbxkit_core::memory::{MemReader, Memory};
use rbxkit_core::offsets::Offsets;

fn u8_at(mem: &Memory, addr: u64) -> Option<u8> {
    let mut b = [0u8; 1];
    mem.read_bytes(addr, &mut b).ok()?;
    Some(b[0])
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
    format!("{class}/{name}")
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
    let mut teams: Vec<u64> = Vec::new();
    let mut humanoids: Vec<u64> = Vec::new();
    let mut hrp = None;
    let mut spawn = None;
    let mut char_parts: Vec<(u64, String)> = Vec::new(); // body parts of first 2 humanoids
    let mut wpn_parts: Vec<(u64, String)> = Vec::new(); // ReplicatedStorage weapon templates

    datamodel::search(&mem, &offsets, dm, 500_000, &mut |class, _name, addr| {
        match class {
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
            "SpawnLocation" if spawn.is_none() => {
                spawn = Some(addr);
            }
            _ => {}
        }
        false
    })
    .expect("search");

    // character body parts of first 2 humanoids
    for h in humanoids.iter().take(2) {
        if let Some(model) = parent_of(&mem, &offsets, *h) {
            let n = datamodel::read_name(&mem, &offsets, model).unwrap_or_default();
            if n == "HumanoidRootPart" {
                // parent is the part, go up
            }
            datamodel::search(&mem, &offsets, model, 50_000, &mut |class, name, addr| {
                if (class == "Part" || class == "MeshPart") && char_parts.len() < 14 {
                    char_parts.push((addr, name.to_string()));
                }
                false
            })
            .expect("search char");
        }
        if let Some(p) = ptr(&mem, *h + 0x460) {
            let nn = datamodel::read_name(&mem, &offsets, p).unwrap_or_default();
            if nn == "HumanoidRootPart" && hrp.is_none() {
                hrp = Some(p);
            }
        }
    }
    // weapon templates: Parts under ReplicatedStorage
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
            if (class == "Part" || class == "MeshPart") && wpn_parts.len() < 8 {
                wpn_parts.push((addr, name.to_string()));
            }
            false
        })
        .expect("search rs parts");
    }

    println!(
        "teams={} humanoids={} hrp={:?} spawn={:?} char_parts={} wpn_parts={}",
        teams.len(),
        humanoids.len(),
        hrp.is_some(),
        spawn.is_some(),
        char_parts.len(),
        wpn_parts.len()
    );

    // Build the diverse part sample: char parts + weapon parts (+ spawn handled separately)
    let mut sample: Vec<(String, u64)> = Vec::new();
    for (a, n) in char_parts.iter().take(8) {
        sample.push((format!("CHAR/{n}"), *a));
    }
    for (a, n) in wpn_parts.iter().take(5) {
        sample.push((format!("WPN/{n}"), *a));
    }

    // ---- 1. Color differential scan ----
    println!("\n=== 1. Color differential scan ===");
    println!("  sample = {}", sample.len());
    let mut candidates: Vec<(String, u64, bool)> = Vec::new(); // (region, offset, is_prim)
                                                               // instance scan
    for off in (0..0x400u64).step_by(4) {
        let mut in_range = 0usize;
        let mut triples: Vec<[f32; 3]> = Vec::new();
        let mut all_same = true;
        let mut first: Option<[f32; 3]> = None;
        for (_label, addr) in &sample {
            let t = [
                f32_at(&mem, *addr + off).unwrap_or(f32::NAN),
                f32_at(&mem, *addr + off + 4).unwrap_or(f32::NAN),
                f32_at(&mem, *addr + off + 8).unwrap_or(f32::NAN),
            ];
            let ok = t.iter().all(|f| f.is_finite() && (0.0..=1.0).contains(f));
            if ok {
                in_range += 1;
            }
            if let Some(f) = first {
                if f != t {
                    all_same = false;
                }
            } else {
                first = Some(t);
            }
            triples.push(t);
        }
        let majority = in_range * 10 >= sample.len() * 6;
        if majority && !all_same && in_range >= sample.len() / 2 {
            candidates.push(("inst".into(), off, false));
            let _ = triples;
        }
    }
    // prim scan
    for off in (0..0x400u64).step_by(4) {
        let mut in_range = 0usize;
        let mut all_same = true;
        let mut first: Option<[f32; 3]> = None;
        for (_label, addr) in &sample {
            let Some(prim) = ptr(&mem, *addr + 0x178) else {
                continue;
            };
            let t = [
                f32_at(&mem, prim + off).unwrap_or(f32::NAN),
                f32_at(&mem, prim + off + 4).unwrap_or(f32::NAN),
                f32_at(&mem, prim + off + 8).unwrap_or(f32::NAN),
            ];
            let ok = t.iter().all(|f| f.is_finite() && (0.0..=1.0).contains(f));
            if ok {
                in_range += 1;
            }
            if let Some(f) = first {
                if f != t {
                    all_same = false;
                }
            } else {
                first = Some(t);
            }
        }
        let majority = in_range * 10 >= sample.len() * 6;
        if majority && !all_same && in_range >= sample.len() / 2 {
            candidates.push(("prim".into(), off, true));
        }
    }
    println!("  candidate offsets (instance+prim), in-range & varying:");
    for (region, off, _is_prim) in &candidates {
        // print per-part triples for this offset
        let base_get = |addr: u64, is_prim: bool| -> Option<u64> {
            if is_prim {
                ptr(&mem, addr + 0x178)
            } else {
                Some(addr)
            }
        };
        let mut vals = Vec::new();
        for (label, addr) in &sample {
            if let Some(b) = base_get(*addr, *_is_prim) {
                let t = [
                    f32_at(&mem, b + *off).unwrap_or(f32::NAN),
                    f32_at(&mem, b + *off + 4).unwrap_or(f32::NAN),
                    f32_at(&mem, b + *off + 8).unwrap_or(f32::NAN),
                ];
                vals.push(format!("{label}=({:.2},{:.2},{:.2})", t[0], t[1], t[2]));
            }
        }
        println!("    {region}+{off:#x}: {}", vals.join("  "));
    }

    // ---- 2. Humanoid.Team wide scan (humanoid + parent model, 0..0x2000) ----
    println!("\n=== 2. Humanoid.Team wide scan ===");
    let team_set: std::collections::HashSet<u64> = teams.iter().copied().collect();
    let team_colors: Vec<u32> = teams
        .iter()
        .filter_map(|t| u32_at(&mem, *t + 0xa0))
        .collect();
    println!("  team colors = {team_colors:?}");
    let scan_team = |obj: u64, label: &str| {
        let mut found = false;
        for off in (0..0x2000u64).step_by(8) {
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
                    found = true;
                }
            }
        }
        // also check for a u32 team-color field
        for off in (0..0x2000u64).step_by(4) {
            if let Some(c) = u32_at(&mem, obj + off) {
                if team_colors.contains(&c) && c != 0 {
                    println!("  {label} +{off:#x} u32 = {c} (matches a TeamColor)");
                    found = true;
                }
            }
        }
        if !found {
            println!("  {label}: no Team pointer/color in 0..0x2000");
        }
    };
    for h in humanoids.iter().take(3) {
        scan_team(*h, &format!("Humanoid {:?}", describe(&mem, &offsets, *h)));
        if let Some(m) = parent_of(&mem, &offsets, *h) {
            scan_team(m, &format!("ParentModel {:?}", describe(&mem, &offsets, m)));
        }
    }

    // ---- 3. Anchored / CanCollide byte separation ----
    println!("\n=== 3. Anchored/CanCollide byte scan ===");
    // Anchored oracle: Spawn (anchored) vs HRP (not anchored).
    // CanCollide oracle: HRP+Spawn (collide) vs weapon templates (may not).
    let spawn = spawn;
    if let (Some(sp), Some(h)) = (spawn, hrp) {
        let sp_prim = ptr(&mem, sp + 0x178);
        let h_prim = ptr(&mem, h + 0x178);
        // scan instance bytes 0x100..0x200 and prim bytes 0x100..0x300
        for (region, base_sp, base_h) in [
            ("inst", sp, h),
            ("prim", sp_prim.unwrap_or(0), h_prim.unwrap_or(0)),
        ] {
            if base_sp == 0 || base_h == 0 {
                continue;
            }
            for off in (0x100u64..0x300).step_by(1) {
                let sb = u8_at(&mem, base_sp + off);
                let hb = u8_at(&mem, base_h + off);
                if let (Some(sb), Some(hb)) = (sb, hb) {
                    // Anchored candidate: set on spawn, clear on HRP
                    if sb & 1 != 0 && hb & 1 == 0 {
                        println!("  {region}+{off:#x}: spawn bit0=1 HRP bit0=0  (Anchored candidate) sp={sb:#04x} hrp={hb:#04x}");
                    }
                    // CanCollide candidate: set on both, but clear on weapon templates
                    // (checked below separately)
                }
            }
        }
        // CanCollide: compare HRP+Spawn (collide) vs weapon templates
        let sp_base = sp_prim.unwrap_or(0);
        for (wa, wn) in wpn_parts.iter().take(3) {
            let Some(wp) = ptr(&mem, *wa + 0x178) else {
                continue;
            };
            let Some(hp) = h_prim else { continue };
            for off in (0x100u64..0x300).step_by(1) {
                if let (Some(hb), Some(wb)) = (u8_at(&mem, hp + off), u8_at(&mem, wp + off)) {
                    // bit set on HRP but clear on weapon template
                    for bit in 0..8 {
                        if hb & (1 << bit) != 0 && wb & (1 << bit) == 0 {
                            // only report if consistent: also set on spawn
                            if let Some(sb) = u8_at(&mem, sp_base + off) {
                                if sb & (1 << bit) != 0 {
                                    println!(
                                        "  bit{bit} @{}+{off:#x}: HRP&Spawn set, WPN({wn}) clear (CanCollide candidate)",
                                        if off >= 0x178 { "prim" } else { "inst" }
                                    );
                                }
                            }
                        }
                    }
                }
            }
        }
        // dump the flags bytes for reference
        if let Some(hp) = h_prim {
            println!(
                "  HRP prim+0x1be={:?}  Spawn prim+0x1be={:?}",
                u8_at(&mem, hp + 0x1be),
                sp_prim.and_then(|p| u8_at(&mem, p + 0x1be))
            );
        }
    }

    println!("\ndone.");
}
