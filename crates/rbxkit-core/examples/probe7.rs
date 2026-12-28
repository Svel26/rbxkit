//! Probe 7: verify M1 property offsets against the live client.
//!
//! Candidate offsets come from two sources:
//! - the rbxoffsets **verified** dump (current client) — preferred;
//! - theo's RbxDumperV2 dump (offsets.imtheo.lol, older client) — only for
//!   fields the verified dump lacks; each must pass a live sanity check.
//!
//! Checks performed (see docs/ROADMAP.md M1):
//! - BasePart reflection props (Transparency/Color3/CastShadow/...)
//! - Primitive subobject discovery via Owner back-pointer (+0x218), then
//!   Rotation/Position/Size/Material/Flags
//! - Camera Position/Rotation/Focus/FieldOfView/CameraType/CameraSubject
//! - Humanoid Health/MaxHealth/WalkSpeed/JumpPower/HumanoidRootPart
//! - Lighting ClockTime/Ambient/OutdoorAmbient/Brightness/Fog/GlobalShadows
//! - World subobject via Gravity signature -> FallenPartsDestroyHeight
//! - Player UserId/Team/Character/LocalPlayer/Neutral/DisplayName
//! - Value* .Value at +0xA0 per type
//! - SpawnLocation Enabled/Neutral/TeamColor
//!
//! Run: `cargo run -p rbxkit-core --example probe7`

use rbxkit_core::attach::Attachment;
use rbxkit_core::datamodel;
use rbxkit_core::memory::{MemReader, Memory};
use rbxkit_core::offsets::Offsets;

// ---- small read helpers ----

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
    // User-mode x64 pointers live below 2^48; anything else is garbage.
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

fn ortho_report(mem: &Memory, base: u64) -> String {
    let rows = [
        vec3_at(mem, base),
        vec3_at(mem, base + 12),
        vec3_at(mem, base + 24),
    ];
    let mut out = String::new();
    for (i, r) in rows.iter().enumerate() {
        match r {
            Some(v) => {
                let len = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
                out.push_str(&format!("  row{i} {} |v|={len:.4}\n", fmt_vec(*v)));
            }
            None => out.push_str(&format!("  row{i} <unreadable>\n")),
        }
    }
    if let (Some(a), Some(b)) = (rows[0], rows[1]) {
        let dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        out.push_str(&format!("  row0.row1 = {dot:.4}\n"));
    }
    out
}

fn main() {
    // Optional PID argument: `cargo run -p rbxkit-core --example probe7 -- <pid>`
    let pid: Option<u32> = std::env::args().nth(1).and_then(|a| a.parse().ok());
    let att = Attachment::attach(pid).expect("attach");
    let mem = Memory::new(att.handle());
    let file =
        rbxkit_core::offsets::load(None, &att.client_version).expect("offset file for client");
    let offsets = Offsets::from_file(&file);
    let dm = datamodel::find_data_model(&mem, &offsets, att.module_base).expect("datamodel");
    println!("dm = {dm:#x}  client = {}\n", att.client_version);

    // ---- one traversal; record the first instance of each target class ----
    const TARGETS: &[&str] = &[
        "Part",
        "MeshPart",
        "Humanoid",
        "HumanoidRootPart",
        "Camera",
        "Lighting",
        "Player",
        "Workspace",
        "SpawnLocation",
        "IntValue",
        "StringValue",
        "NumberValue",
        "Vector3Value",
        "BoolValue",
        "ObjectValue",
        "Color3Value",
        "Team",
    ];
    let mut found: Vec<(String, u64)> = Vec::new();
    let mut local_player = None;
    datamodel::search(&mem, &offsets, dm, 300_000, &mut |class, _name, addr| {
        if TARGETS.contains(&class) && !found.iter().any(|(c, _)| c == class) {
            found.push((class.to_string(), addr));
        }
        if class == "Player" && local_player.is_none() && u8_at(&mem, addr + 0x118) == Some(1) {
            local_player = Some(addr);
        }
        false
    })
    .expect("search");

    let get = |cls: &str| found.iter().find(|(c, _)| c == cls).map(|(_, a)| *a);
    println!("found:");
    for (cls, addr) in &found {
        println!("  {cls:<18} {}", describe(&mem, &offsets, *addr));
    }
    if let Some(lp) = local_player {
        println!("  local player      {}", describe(&mem, &offsets, lp));
    }

    // ---- A. BasePart ----
    let part = get("Part").or_else(|| get("MeshPart"));
    if let Some(part) = part {
        println!("\n=== BasePart {} ===", describe(&mem, &offsets, part));
        println!(
            "Transparency@0x118 = {:?}   Reflectance@0xF4 = {:?}",
            f32_at(&mem, part + 0x118),
            f32_at(&mem, part + 0xF4)
        );
        let rgb = [
            u8_at(&mem, part + 0x11C),
            u8_at(&mem, part + 0x11D),
            u8_at(&mem, part + 0x11E),
        ];
        println!("Color3@0x11C as u8x3 = {:?}", rgb);
        println!(
            "CastShadow@0x120 = {:?}  Locked@0x121 = {:?}  Massless@0x122 = {:?}",
            u8_at(&mem, part + 0x120),
            u8_at(&mem, part + 0x121),
            u8_at(&mem, part + 0x122)
        );

        // Primitive subobject: scan instance header for a pointer P with
        // [P + 0x218] == part (Owner back-pointer, theo's Primitive layout).
        let mut prim = None;
        for off in (0..0x400).step_by(8) {
            if let Some(p) = ptr(&mem, part + off) {
                if mem.read_u64(p + 0x218).unwrap_or(0) == part {
                    prim = Some((off, p));
                    break;
                }
            }
        }
        match prim {
            Some((off, p)) => {
                println!("Primitive: [part+{off:#x}] -> {p:#x} (owner back-pointer OK)");
                println!("Rotation@0xB0 (theo):\n{}", ortho_report(&mem, p + 0xB0));
                println!("Position@0xD4 = {:?}", vec3_at(&mem, p + 0xD4).map(fmt_vec));
                println!(
                    "Size@0x1C4     = {:?}",
                    vec3_at(&mem, p + 0x1C4).map(fmt_vec)
                );
                println!(
                    "Material@0x24E u8={:?}  (as f32: {:?})",
                    u8_at(&mem, p + 0x24E),
                    f32_at(&mem, p + 0x24E)
                );
                let flags = u32_at(&mem, p + 0x1BE);
                println!(
                    "Flags@0x1BE u32={}  Anchored={:?} CanCollide={:?} CanTouch={:?} CanQuery={:?}",
                    match flags {
                        Some(f) => format!("{f:#010x}"),
                        None => "??????????".to_string(),
                    },
                    flags.map(|f| f & 0x2 != 0),
                    flags.map(|f| f & 0x8 != 0),
                    flags.map(|f| f & 0x10 != 0),
                    flags.map(|f| f & 0x20 != 0)
                );
                // Cross-check lolct hint: inline CFrame-ish data at part+0x128?
                println!("part+0x128 as 4 vec3s (lolct 'CFrame' hint):");
                for i in 0..4 {
                    if let Some(v) = vec3_at(&mem, part + 0x128 + i as u64 * 12) {
                        println!("  [{i}] {}", fmt_vec(v));
                    }
                }
            }
            None => println!("Primitive: NOT FOUND via owner back-pointer scan (+0..0x400)"),
        }
    } else {
        println!("\n=== BasePart: no Part/MeshPart found ===");
    }

    // ---- B. Camera ----
    if let Some(cam) = get("Camera") {
        println!("\n=== Camera {} ===", describe(&mem, &offsets, cam));
        println!(
            "Position@0xE4 = {:?}",
            vec3_at(&mem, cam + 0xE4).map(fmt_vec)
        );
        println!("Rotation@0xC0 (theo):\n{}", ortho_report(&mem, cam + 0xC0));
        println!(
            "Focus@0xF0    = {:?}",
            vec3_at(&mem, cam + 0xF0).map(fmt_vec)
        );
        println!("FieldOfView@0x128 (theo) = {:?}", f32_at(&mem, cam + 0x128));
        println!("CameraType@0x120 (theo)  = {:?}", u32_at(&mem, cam + 0x120));
        if let Some(subj) = ptr(&mem, cam + 0xB0) {
            println!(
                "CameraSubject@0xB0     = {}",
                describe(&mem, &offsets, subj)
            );
        } else {
            println!("CameraSubject@0xB0     = null");
        }
    }

    // ---- C. Humanoid ----
    if let Some(hum) = get("Humanoid") {
        println!("\n=== Humanoid {} ===", describe(&mem, &offsets, hum));
        println!(
            "Health@0x184={:?}  MaxHealth@0x1A0={:?}  WalkSpeed@0x1C8={:?}  JumpPower@0x19C(theo)={:?}  JumpHeight@0x198={:?}  HipHeight@0x188={:?}",
            f32_at(&mem, hum + 0x184),
            f32_at(&mem, hum + 0x1A0),
            f32_at(&mem, hum + 0x1C8),
            f32_at(&mem, hum + 0x19C),
            f32_at(&mem, hum + 0x198),
            f32_at(&mem, hum + 0x188)
        );
        println!(
            "UseJumpPower@0x1D9={:?}  PlatformStand@0x1D5={:?}  Sit@0x1DB={:?}",
            u8_at(&mem, hum + 0x1D9),
            u8_at(&mem, hum + 0x1D5),
            u8_at(&mem, hum + 0x1DB)
        );
        if let Some(rpt) = ptr(&mem, hum + 0x468) {
            println!("HumanoidRootPart@0x468 = {}", describe(&mem, &offsets, rpt));
        } else {
            println!("HumanoidRootPart@0x468 = null");
        }
        println!("HumanoidState@0x8B0 u32 = {:?}", u32_at(&mem, hum + 0x8B0));
    }

    // ---- D. Lighting ----
    if let Some(lit) = get("Lighting") {
        println!("\n=== Lighting {} ===", describe(&mem, &offsets, lit));
        println!(
            "ClockTime@0xB0(theo)={:?}  Brightness@0x104={:?}  GlobalShadows@0x134={:?}",
            f32_at(&mem, lit + 0xB0),
            f32_at(&mem, lit + 0x104),
            u8_at(&mem, lit + 0x134)
        );
        println!(
            "Ambient@0xB8     f32x3={:?}  u8x3={:?}",
            vec3_at(&mem, lit + 0xB8).map(fmt_vec),
            [
                u8_at(&mem, lit + 0xB8),
                u8_at(&mem, lit + 0xB9),
                u8_at(&mem, lit + 0xBA)
            ]
        );
        println!(
            "OutdoorAmbient@0xE8 f32x3={:?}  u8x3={:?}",
            vec3_at(&mem, lit + 0xE8).map(fmt_vec),
            [
                u8_at(&mem, lit + 0xE8),
                u8_at(&mem, lit + 0xE9),
                u8_at(&mem, lit + 0xEA)
            ]
        );
        println!(
            "FogEnd@0x118={:?}  FogStart@0x11C={:?}  FogColor@0xDC f32x3={:?}",
            f32_at(&mem, lit + 0x118),
            f32_at(&mem, lit + 0x11C),
            vec3_at(&mem, lit + 0xDC).map(fmt_vec)
        );
    }

    // ---- E. World subobject (via Workspace) ----
    if let Some(ws) = get("Workspace") {
        println!("\n=== World (via Workspace) ===");
        // theo: Workspace.World = 0x3F8; World.Gravity = 0x218; FP DH = 0x20C
        let mut world = None;
        if let Some(w) = ptr(&mem, ws + 0x3F8) {
            let g = f32_at(&mem, w + 0x218);
            println!(
                "[ws+0x3F8] -> {w:#x}; [w+0x218] as f32 = {:?} (expect ~196.2 if World)",
                g
            );
            if g.map(|g| (180.0..210.0).contains(&g)).unwrap_or(false) {
                world = Some(w);
            }
        }
        if world.is_none() {
            // Scan: find P in [ws+0x300..0x520] with f32 at P+0x218 ~ gravity.
            for off in (0x300..0x520).step_by(8) {
                if let Some(p) = ptr(&mem, ws + off) {
                    if let Some(g) = f32_at(&mem, p + 0x218) {
                        if (180.0..210.0).contains(&g) {
                            println!("World found: [ws+{off:#x}] -> {p:#x} (gravity {g})");
                            world = Some(p);
                            break;
                        }
                    }
                }
            }
        }
        if let Some(w) = world {
            println!(
                "Gravity@0x218={:?}  FallenPartsDestroyHeight@0x20C={:?}",
                f32_at(&mem, w + 0x218),
                f32_at(&mem, w + 0x20C)
            );
        } else {
            println!("World: NOT FOUND (gravity signature scan +0x300..0x520)");
        }
    }

    // ---- F. Player ----
    let players: Vec<u64> = if let Some(lp) = local_player {
        vec![lp]
    } else {
        found
            .iter()
            .filter(|(c, _)| c == "Player")
            .map(|(_, a)| *a)
            .collect()
    };
    for pl in players.iter().take(2) {
        println!("\n=== Player {} ===", describe(&mem, &offsets, *pl));
        println!(
            "UserId@0xB8(theo) u32={:?} u64={:?}   LocalPlayer@0x118={:?}",
            u32_at(&mem, *pl + 0xB8),
            mem.read_u64(*pl + 0xB8).ok(),
            u8_at(&mem, *pl + 0x118)
        );
        println!(
            "Neutral@0x409={:?}  RespawnTime@0x138={:?}",
            u8_at(&mem, *pl + 0x409),
            f32_at(&mem, *pl + 0x138)
        );
        if let Some(team) = ptr(&mem, *pl + 0x2E0) {
            println!("Team@0x2E0(theo)      = {}", describe(&mem, &offsets, team));
        } else {
            println!("Team@0x2E0(theo)      = null");
        }
        if let Some(ch) = ptr(&mem, *pl + 0x2A0) {
            println!("Character@0x2A0(theo) = {}", describe(&mem, &offsets, ch));
        } else {
            println!("Character@0x2A0(theo) = null");
        }
        // DisplayName@0x120: container->SSO or inline SSO?
        if let Some(c) = ptr(&mem, *pl + 0x120) {
            match mem.read_string(c) {
                Ok(s) => println!("DisplayName@0x120 container->SSO = {s:?}"),
                Err(e) => println!("DisplayName@0x120 container->SSO FAILED: {e}"),
            }
        } else {
            match mem.read_string(*pl + 0x120) {
                Ok(s) => println!("DisplayName@0x120 inline SSO = {s:?}"),
                Err(e) => println!("DisplayName@0x120 inline SSO FAILED: {e}"),
            }
        }
    }

    // ---- G. Value* ----
    println!("\n=== Value* (.Value @ +0xA0) ===");
    for (cls, addr) in found.iter().filter(|(c, _)| {
        c.starts_with("Value")
            || matches!(
                c.as_str(),
                "IntValue"
                    | "StringValue"
                    | "NumberValue"
                    | "Vector3Value"
                    | "BoolValue"
                    | "ObjectValue"
                    | "Color3Value"
            )
    }) {
        let name = datamodel::read_name(&mem, &offsets, *addr).unwrap_or_default();
        print!("{cls} {name:?}: ");
        match cls.as_str() {
            "IntValue" | "NumberValue" => println!(
                "f32={:?} f64={:?}",
                f32_at(&mem, *addr + 0xA0),
                f64_at(&mem, *addr + 0xA0)
            ),
            "BoolValue" => println!("u8={:?}", u8_at(&mem, *addr + 0xA0)),
            "Vector3Value" => println!("f32x3={:?}", vec3_at(&mem, *addr + 0xA0).map(fmt_vec)),
            "Color3Value" => println!(
                "u8x3={:?} f32x3={:?}",
                [
                    u8_at(&mem, *addr + 0xA0),
                    u8_at(&mem, *addr + 0xA1),
                    u8_at(&mem, *addr + 0xA2)
                ],
                vec3_at(&mem, *addr + 0xA0).map(fmt_vec)
            ),
            "ObjectValue" => match ptr(&mem, *addr + 0xA0) {
                Some(t) => println!("{}", describe(&mem, &offsets, t)),
                None => println!("null"),
            },
            "StringValue" => {
                if let Some(c) = ptr(&mem, *addr + 0xA0) {
                    println!("container->SSO={:?}", mem.read_string(c));
                } else {
                    println!("inline SSO={:?}", mem.read_string(*addr + 0xA0));
                }
            }
            _ => println!("?"),
        }
    }

    // ---- H. SpawnLocation ----
    if let Some(sl) = get("SpawnLocation") {
        println!("\n=== SpawnLocation {} ===", describe(&mem, &offsets, sl));
        println!(
            "Enabled@0x1D9={:?}  Neutral@0x1DA={:?}  AllowTeamChange@0x1D8={:?}  Duration@0x1D0 f32={:?} u8={:?}  TeamColor@0x1D4 f32x3={:?}",
            u8_at(&mem, sl + 0x1D9),
            u8_at(&mem, sl + 0x1DA),
            u8_at(&mem, sl + 0x1D8),
            f32_at(&mem, sl + 0x1D0),
            u8_at(&mem, sl + 0x1D0),
            vec3_at(&mem, sl + 0x1D4).map(fmt_vec)
        );
    }

    println!("\ndone.");
}
