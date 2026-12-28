//! Probe 8: resolve the M1 property-offset gaps that probe7 left open.
//!
//! Gaps: Primitive subobject (owner back-pointer), ClockTime, World +
//! FallenPartsDestroyHeight, Player UserId/Character/Team/LocalPlayer/
//! RespawnTime, Humanoid.HumanoidRootPart, IntValue integer width.
//!
//! Strategy: memory-driven discovery instead of guessing —
//! - local player via Camera.CameraSubject -> Humanoid -> Parent chain;
//! - Character/Team/HumanoidRootPart by scanning instance headers for
//!   pointers whose target describes as the expected class/name;
//! - World by gravity signature over a wide pointer scan;
//! - ClockTime by value-range scan over the Lighting header.
//!
//! Run: `cargo run -p rbxkit-core --example probe8`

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

fn i32_at(mem: &Memory, addr: u64) -> Option<i32> {
    let mut b = [0u8; 4];
    mem.read_bytes(addr, &mut b).ok()?;
    Some(i32::from_le_bytes(b))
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

fn i64_at(mem: &Memory, addr: u64) -> Option<i64> {
    let mut b = [0u8; 8];
    mem.read_bytes(addr, &mut b).ok()?;
    Some(i64::from_le_bytes(b))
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

fn describe(mem: &Memory, offsets: &Offsets, addr: u64) -> String {
    let class = datamodel::read_class(mem, offsets, addr).unwrap_or_default();
    let name = datamodel::read_name(mem, offsets, addr).unwrap_or_default();
    format!("{addr:#x} class={class:?} name={name:?}")
}

fn hexdump(mem: &Memory, addr: u64, len: usize) -> String {
    let mut buf = vec![0u8; len];
    match mem.read_bytes(addr, &mut buf) {
        Ok(()) => buf
            .chunks(16)
            .map(|row| {
                row.iter()
                    .map(|b| format!("{b:02x}"))
                    .collect::<Vec<_>>()
                    .join(" ")
            })
            .collect::<Vec<_>>()
            .join("\n  "),
        Err(e) => format!("<unreadable: {e}>"),
    }
}

/// Scan `[base, base+len)` step 8 for pointer slots whose target satisfies
/// `pred`; report every hit.
fn scan_ptrs(
    mem: &Memory,
    _offsets: &Offsets,
    base: u64,
    len: u64,
    pred: &dyn Fn(u64) -> Option<String>,
) -> Vec<(u64, String)> {
    let mut hits = Vec::new();
    for off in (0..len).step_by(8) {
        if let Some(p) = ptr(mem, base + off) {
            if let Some(desc) = pred(p) {
                hits.push((off, desc));
            }
        }
    }
    hits
}

fn main() {
    let att = Attachment::attach(None).expect("attach");
    let mem = Memory::new(att.handle());
    let file =
        rbxkit_core::offsets::load(None, &att.client_version).expect("offset file for client");
    let offsets = Offsets::from_file(&file);
    let dm = datamodel::find_data_model(&mem, &offsets, att.module_base).expect("datamodel");
    println!("dm = {dm:#x}  client = {}\n", att.client_version);

    // ---- one traversal; collect every instance of interest ----
    let mut parts: Vec<u64> = Vec::new();
    let mut humanoids: Vec<u64> = Vec::new();
    let mut players: Vec<u64> = Vec::new();
    let mut camera = None;
    let mut lighting = None;
    let mut workspace = None;
    let mut teams: Vec<u64> = Vec::new();
    let mut values: Vec<(String, u64)> = Vec::new();
    datamodel::search(&mem, &offsets, dm, 300_000, &mut |class, _name, addr| {
        match class {
            "Part" | "MeshPart" => {
                if parts.len() < 4 {
                    parts.push(addr)
                }
            }
            "Humanoid" => {
                if humanoids.len() < 4 {
                    humanoids.push(addr)
                }
            }
            "Player" => players.push(addr),
            "Camera" => {
                if camera.is_none() {
                    camera = Some(addr)
                }
            }
            "Lighting" => {
                if lighting.is_none() {
                    lighting = Some(addr)
                }
            }
            "Workspace" => {
                if workspace.is_none() {
                    workspace = Some(addr)
                }
            }
            "Team" => teams.push(addr),
            c if c.ends_with("Value") => values.push((c.to_string(), addr)),
            _ => {}
        }
        false
    })
    .expect("search");

    println!(
        "parts={} humanoids={} players={} teams={} cameras={:?} lighting={:?} workspace={:?}\nvalues={}",
        parts.len(),
        humanoids.len(),
        players.len(),
        teams.len(),
        camera,
        lighting,
        workspace,
        values.iter()
            .map(|(c, _)| c.as_str())
            .collect::<Vec<_>>()
            .join(",")
    );
    for t in &teams {
        println!("  team {}", describe(&mem, &offsets, *t));
    }

    // ---- A. local player via CameraSubject chain ----
    let mut local_player = None;
    if let Some(cam) = camera {
        println!("\n=== local-player chain ===");
        if let Some(subj) = ptr(&mem, cam + 0xB0) {
            println!("CameraSubject@0xB0 = {}", describe(&mem, &offsets, subj));
            if let Some(model) = ptr(&mem, subj + 0x60) {
                println!("  .Parent@0x60      = {}", describe(&mem, &offsets, model));
                if let Some(pl) = ptr(&mem, model + 0x60) {
                    println!("  .Parent@0x60      = {}", describe(&mem, &offsets, pl));
                    if players.contains(&pl) {
                        local_player = Some(pl);
                    }
                }
            }
        }
        if let Some(ws) = workspace {
            if let Some(cc) = ptr(&mem, ws + 0x4D0) {
                println!(
                    "Workspace.CurrentCamera@0x4D0 = {} (== camera? {})",
                    describe(&mem, &offsets, cc),
                    cc == cam
                );
            }
        }
    }
    println!("local_player = {local_player:?}");
    for p in &players {
        let mark = if Some(*p) == local_player {
            " <== LOCAL"
        } else {
            ""
        };
        println!(
            "  player {} u8@0x118={:?} u8@0x119={:?}{mark}",
            describe(&mem, &offsets, *p),
            u8_at(&mem, *p + 0x118),
            u8_at(&mem, *p + 0x119)
        );
    }

    // ---- B. Primitive discovery ----
    if let Some(part) = parts.first().copied() {
        println!(
            "\n=== Primitive (part {} ) ===",
            describe(&mem, &offsets, part)
        );
        // dump BasePart tail bytes around the reflection props
        println!(
            "part+0x110..0x160:\n  {}",
            hexdump(&mem, part + 0x110, 0x50)
        );
        // verified dump says BasePart.Primitive = 0x178
        if let Some(p) = ptr(&mem, part + 0x178) {
            println!("[part+0x178] = {}", describe(&mem, &offsets, p));
            // find the owner back-pointer inside the candidate primitive
            let hits = scan_ptrs(&mem, &offsets, p, 0x300, &|t| {
                if t == part {
                    Some(describe(&mem, &offsets, t))
                } else {
                    None
                }
            });
            for (off, d) in &hits {
                println!("  owner back-pointer at prim+{off:#x} -> {d}");
            }
            if hits.is_empty() {
                println!("  no slot in prim+0..0x300 points back at the part");
            }
        } else {
            println!("[part+0x178] not a pointer");
        }
        // wide scan: any P in part+0..0x800 with [P+owner]==part for owner
        // offsets 0x200..0x280 (theo says 0x218)
        'outer: for off in (0..0x800).step_by(8) {
            let Some(p) = ptr(&mem, part + off) else {
                continue;
            };
            for owner in (0x200..0x288).step_by(8) {
                if mem.read_u64(p + owner).unwrap_or(0) == part {
                    println!(
                        "primitive candidate: [part+{off:#x}] -> {p:#x}, owner slot +{owner:#x}"
                    );
                    break 'outer;
                }
            }
        }
    }

    // ---- C. ClockTime scan over Lighting ----
    if let Some(lit) = lighting {
        println!(
            "\n=== ClockTime candidates (Lighting {} ) ===",
            describe(&mem, &offsets, lit)
        );
        for off in (0x90..0x150).step_by(4) {
            if let Some(v) = f32_at(&mem, lit + off) {
                if v.is_finite() && (0.0..24.0).contains(&v) {
                    println!("  f32@{off:#x} = {v}");
                }
            }
        }
        println!(
            "  (anchor check: Brightness@0x104={:?} GlobalShadows@0x134={:?})",
            f32_at(&mem, lit + 0x104),
            u8_at(&mem, lit + 0x134)
        );
    }

    // ---- D. World via gravity signature ----
    if let Some(ws) = workspace {
        println!(
            "\n=== World (Workspace {} ) ===",
            describe(&mem, &offsets, ws)
        );
        if let Some(t) = f64_at(&mem, ws + 0x4F0) {
            println!("DistributedGameTime@0x4F0 f64 = {t}");
        }
        if let Some(t) = f64_at(&mem, ws + 0x4C0) {
            println!("[ws+0x4C0] (theo) f64 = {t}");
        }
        let mut found = false;
        for off in (0..0x900).step_by(8) {
            let Some(p) = ptr(&mem, ws + off) else {
                continue;
            };
            for sub in (0x200..0x270).step_by(4) {
                if let Some(g) = f32_at(&mem, p + sub) {
                    if g.is_finite() && (150.0..250.0).contains(&g) {
                        let fpdh = f32_at(&mem, p + 0x20C);
                        println!(
                            "World candidate: [ws+{off:#x}] -> {p:#x}; f32@+{sub:#x}={g}; f32@+0x20C={fpdh:?}"
                        );
                        found = true;
                    }
                }
            }
        }
        if !found {
            println!("no gravity-signature World found in ws+0..0x900");
        }
    }

    // ---- E. Player internals ----
    let mut player_targets: Vec<u64> = Vec::new();
    if let Some(lp) = local_player {
        player_targets.push(lp);
    }
    for p in players.iter().take(2) {
        if !player_targets.contains(p) {
            player_targets.push(*p);
        }
    }
    for pl in player_targets {
        println!("\n=== Player {} ===", describe(&mem, &offsets, pl));
        println!("  0xA0..0xD0:\n    {}", hexdump(&mem, pl + 0xA0, 0x30));
        println!("  0x110..0x148:\n    {}", hexdump(&mem, pl + 0x110, 0x38));
        println!(
            "  UserId candidates: u32@0xB8={:?} u64@0xB8={:?} u32@0xE8={:?} u64@0xE8={:?}",
            u32_at(&mem, pl + 0xB8),
            mem.read_u64(pl + 0xB8).ok(),
            u32_at(&mem, pl + 0xE8),
            mem.read_u64(pl + 0xE8).ok()
        );
        println!(
            "  RespawnTime@0x138: f32={:?} f64={:?} i32={:?} u32={:?}",
            f32_at(&mem, pl + 0x138),
            f64_at(&mem, pl + 0x138),
            i32_at(&mem, pl + 0x138),
            u32_at(&mem, pl + 0x138)
        );
        if let Some(u) = ptr(&mem, pl + 0xA0) {
            println!(
                "  [pl+0xA0] (dump 'User') = {}\n    {}",
                describe(&mem, &offsets, u),
                hexdump(&mem, u, 0x20)
            );
        }
        // Character / Team by header scan
        let hits = scan_ptrs(&mem, &offsets, pl, 0x600, &|t| {
            let class = datamodel::read_class(&mem, &offsets, t).unwrap_or_default();
            if class == "Team" || class == "Model" {
                Some(describe(&mem, &offsets, t))
            } else {
                None
            }
        });
        for (off, d) in &hits {
            println!("  ptr@{off:#x} -> {d}");
        }
        if hits.is_empty() {
            println!("  no Team/Model pointer in pl+0..0x600");
        }
    }

    // ---- F. Humanoid internals ----
    for hum in humanoids.iter().take(2) {
        println!("\n=== Humanoid {} ===", describe(&mem, &offsets, *hum));
        println!(
            "  JumpPower@0x19C={:?} UseJumpPower@0x1D9={:?} PlatformStand@0x1D5={:?} @0x1D6={:?} Sit@0x1DB={:?}",
            f32_at(&mem, hum + 0x19C),
            u8_at(&mem, hum + 0x1D9),
            u8_at(&mem, hum + 0x1D5),
            u8_at(&mem, hum + 0x1D6),
            u8_at(&mem, hum + 0x1DB)
        );
        // HumanoidRootPart by name scan
        let hrp = scan_ptrs(&mem, &offsets, *hum, 0x600, &|t| {
            let name = datamodel::read_name(&mem, &offsets, t).unwrap_or_default();
            if name == "HumanoidRootPart" {
                Some(describe(&mem, &offsets, t))
            } else {
                None
            }
        });
        for (off, d) in &hrp {
            println!("  HumanoidRootPart ptr@{off:#x} -> {d}");
        }
        if hrp.is_empty() {
            println!("  no HumanoidRootPart-named pointer in hum+0..0x600");
        }
        // Humanoid.Team by class scan
        let team = scan_ptrs(&mem, &offsets, *hum, 0x600, &|t| {
            let class = datamodel::read_class(&mem, &offsets, t).unwrap_or_default();
            if class == "Team" {
                Some(describe(&mem, &offsets, t))
            } else {
                None
            }
        });
        for (off, d) in &team {
            println!("  Team ptr@{off:#x} -> {d}");
        }
        if team.is_empty() {
            println!("  no Team pointer in hum+0..0x600");
        }
    }

    // ---- G. Value widths ----
    println!("\n=== Value widths ===");
    for (cls, addr) in &values {
        let name = datamodel::read_name(&mem, &offsets, *addr).unwrap_or_default();
        print!("  {cls} {name:?}: ");
        match cls.as_str() {
            "IntValue" => println!(
                "i32={:?} u32={:?} i64={:?} f32={:?}",
                i32_at(&mem, *addr + 0xA0),
                u32_at(&mem, *addr + 0xA0),
                i64_at(&mem, *addr + 0xA0),
                f32_at(&mem, *addr + 0xA0)
            ),
            "NumberValue" | "DoubleValue" => println!(
                "f64={:?} f32={:?} i64={:?}",
                f64_at(&mem, *addr + 0xA0),
                f32_at(&mem, *addr + 0xA0),
                i64_at(&mem, *addr + 0xA0)
            ),
            "BoolValue" => println!("u8={:?}", u8_at(&mem, *addr + 0xA0)),
            "Color3Value" => println!(
                "u8x3=[{:?},{:?},{:?}] f32x3={:?}",
                u8_at(&mem, *addr + 0xA0),
                u8_at(&mem, *addr + 0xA1),
                u8_at(&mem, *addr + 0xA2),
                vec3_at(&mem, *addr + 0xA0).map(fmt_vec)
            ),
            "Vector3Value" => println!("f32x3={:?}", vec3_at(&mem, *addr + 0xA0).map(fmt_vec)),
            "ObjectValue" => println!(
                "ptr={:?}",
                ptr(&mem, *addr + 0xA0).map(|t| describe(&mem, &offsets, t))
            ),
            "StringValue" => match ptr(&mem, *addr + 0xA0) {
                Some(c) => println!("container->SSO={:?}", mem.read_string(c)),
                None => println!("inline SSO={:?}", mem.read_string(*addr + 0xA0)),
            },
            _ => println!("?"),
        }
    }

    println!("\ndone.");
}
