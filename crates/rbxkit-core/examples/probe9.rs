//! Probe 9: structural verification of the remaining M1 gaps.
//!
//! - Primitive subobject field layout (Rotation orthonormality scan, Size via
//!   HumanoidRootPart ~(2,2,1) oracle, Position via camera-position oracle);
//! - World object (wide gravity scan + worldStepsPerSec + FPDH);
//! - ClockTime (two-read delta scan — clock time advances, static floats don't);
//! - non-SSO StringValue storage;
//! - CFrameValue layout (orthonormal-block scan);
//! - Player "User" subobject at +0xA0 (chunked reads, userId search);
//! - Player.Team candidate offsets (game has no teams — record nulls).
//!
//! Run: `cargo run -p rbxkit-core --example probe9`

use std::thread;
use std::time::Duration;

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

fn main() {
    let att = Attachment::attach(None).expect("attach");
    let mem = Memory::new(att.handle());
    let file =
        rbxkit_core::offsets::load(None, &att.client_version).expect("offset file for client");
    let offsets = Offsets::from_file(&file);
    let dm = datamodel::find_data_model(&mem, &offsets, att.module_base).expect("datamodel");
    println!("dm = {dm:#x}  client = {}\n", att.client_version);

    // ---- traversal: collect targets ----
    let mut parts: Vec<u64> = Vec::new();
    let mut hrp = None;
    let mut humanoids: Vec<u64> = Vec::new();
    let mut players: Vec<u64> = Vec::new();
    let mut camera = None;
    let mut lighting = None;
    let mut workspace = None;
    let mut cfv = None;
    let mut sv_ok = None;
    let mut sv_fail = None;
    datamodel::search(&mem, &offsets, dm, 300_000, &mut |class, name, addr| {
        match class {
            "Part" | "MeshPart" => {
                if parts.len() < 8 {
                    parts.push(addr)
                }
                if name == "HumanoidRootPart" && hrp.is_none() {
                    hrp = Some(addr)
                }
            }
            "Humanoid" => {
                if humanoids.len() < 2 {
                    humanoids.push(addr)
                }
            }
            "Player" => {
                if players.len() < 3 {
                    players.push(addr)
                }
            }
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
            "CFrameValue" => {
                if cfv.is_none() {
                    cfv = Some(addr)
                }
            }
            "StringValue" => {
                let direct = mem.read_string(addr + 0xA0);
                match direct {
                    Ok(_) if sv_ok.is_none() => sv_ok = Some(addr),
                    Err(_) if sv_fail.is_none() && ptr(&mem, addr + 0xA0).is_some() => {
                        sv_fail = Some(addr)
                    }
                    _ => {}
                }
            }
            _ => {}
        }
        false
    })
    .expect("search");

    println!(
        "parts={n} hrp={hrp:?} players={p} camera={camera:?} lighting={lighting:?} workspace={workspace:?} cfv={cfv:?} sv_ok={sv_ok:?} sv_fail={sv_fail:?}",
        n = parts.len(),
        p = players.len()
    );

    // ---- 1. Primitive layout ----
    if let Some(part) = parts.first().copied() {
        println!(
            "\n=== Primitive (part {} ) ===",
            describe(&mem, &offsets, part)
        );
        if let Some(p) = ptr(&mem, part + 0x178) {
            println!("[part+0x178] = {p:#x}");
            let owner = mem.read_u64(p + 0x220).ok();
            println!("  owner@[p+0x220] == part? {:?}", owner == Some(part));
            // Rotation: orthonormal 3x3 scan
            for off in (0x80..0x140).step_by(4) {
                if let Some((d01, d02, d12)) = ortho_ok(&mem, p + off as u64) {
                    println!("  Rotation candidate @{off:#x}: orthonormal (d01={d01:.4} d02={d02:.4} d12={d12:.4})");
                }
            }
            // Size via HRP oracle
            if let Some(h) = hrp {
                if let Some(q) = ptr(&mem, h + 0x178) {
                    println!(
                        "  HRP primitive [hrp+0x178] = {q:#x}; owner ok? {:?}",
                        mem.read_u64(q + 0x220).ok() == Some(h)
                    );
                    for off in (0x100..0x280).step_by(4) {
                        if let Some(v) = vec3_at(&mem, q + off as u64) {
                            let in_range =
                                v.iter().all(|c| c.is_finite() && (0.05..200.0).contains(c));
                            if in_range {
                                println!("  Size candidate @{off:#x} = {}", fmt_vec(v));
                            }
                        }
                    }
                }
            }
            // Material candidate: small u8 enum values
            for off in (0x230..0x280).step_by(2) {
                if let Some(m) = u8_at(&mem, p + off as u64) {
                    if (1..=40).contains(&m) {
                        // only print if neighbors look non-material-ish to reduce noise
                        println!("  Material u8 candidate @{off:#x} = {m}");
                    }
                }
            }
        } else {
            println!("[part+0x178] not a pointer");
        }
    }

    // ---- 1b. Position via camera oracle ----
    if let (Some(cam), Some(h)) = (camera, hrp) {
        let cam_pos = vec3_at(&mem, cam + 0xE4);
        println!(
            "\n=== Primitive Position (camera @ {} ) ===",
            cam_pos.map(fmt_vec).unwrap_or_default()
        );
        if let Some(q) = ptr(&mem, h + 0x178) {
            for off in (0x80..0x280).step_by(4) {
                if let Some(v) = vec3_at(&mem, q + off as u64) {
                    if let Some(cp) = cam_pos {
                        let d = [(v[0] - cp[0]).powi(2)
                            + (v[1] - cp[1]).powi(2)
                            + (v[2] - cp[2]).powi(2)][0];
                        if d.is_finite() && d < 2500.0 && v.iter().all(|c| c.abs() < 100_000.0) {
                            println!(
                                "  Position candidate @{off:#x} = {} (dist² to cam = {d:.1})",
                                fmt_vec(v)
                            );
                        }
                    }
                }
            }
        }
    }

    // ---- 2. World ----
    if let Some(ws) = workspace {
        println!("\n=== World scan ===");
        let mut hits = 0;
        for off in (0..0x2000).step_by(8) {
            let Some(p) = ptr(&mem, ws + off) else {
                continue;
            };
            for sub in (0..0x400).step_by(4) {
                if let Some(g) = f32_at(&mem, p + sub as u64) {
                    if g.is_finite() && (150.0..260.0).contains(&g) {
                        let wssp = f32_at(&mem, p + 0x868);
                        // FPDH: negative float in plausible range
                        let mut fpdh = None;
                        for f in (0..0x400).step_by(4) {
                            if let Some(v) = f32_at(&mem, p + f as u64) {
                                if v.is_finite() && (-2000.0..-10.0).contains(&v) {
                                    fpdh = Some((f, v));
                                    break;
                                }
                            }
                        }
                        println!(
                            "  [ws+{off:#x}] -> {p:#x}: gravity-like f32@+{sub:#x}={g}; wssp@+0x868={wssp:?}; fpdh={fpdh:?}"
                        );
                        hits += 1;
                        if hits >= 10 {
                            break;
                        }
                    }
                }
            }
            if hits >= 10 {
                break;
            }
        }
        if hits == 0 {
            println!("  no gravity-like floats found");
        }
    }

    // ---- 3. ClockTime delta scan ----
    if let Some(lit) = lighting {
        println!("\n=== ClockTime delta scan (3s) ===");
        let mut snap1: Vec<(u64, f32)> = Vec::new();
        for off in (0..0x320).step_by(4) {
            if let Some(v) = f32_at(&mem, lit + off) {
                if v.is_finite() {
                    snap1.push((off, v));
                }
            }
        }
        thread::sleep(Duration::from_secs(3));
        let mut changed = 0;
        for (off, a) in &snap1 {
            if let Some(b) = f32_at(&mem, lit + *off) {
                if b.is_finite() && (a - b).abs() > 1e-9 && b.abs() < 100.0 {
                    println!("  f32@{off:#x}: {a} -> {b}");
                    changed += 1;
                }
            }
        }
        if changed == 0 {
            println!("  no changing floats in Lighting+0..0x320 (time may be frozen, or ClockTime is elsewhere/f64)");
            // try f64 scan
            for off in (0..0x320).step_by(8) {
                if let Some(v) = f64_at(&mem, lit + off) {
                    if v.is_finite() && (0.0..24.0).contains(&v) {
                        println!("  f64@{off:#x} = {v} (static candidate)");
                    }
                }
            }
        }
    }

    // ---- 4. StringValue storage ----
    if let Some(a) = sv_ok {
        println!(
            "\n=== StringValue (inline SSO ok) {} ===",
            describe(&mem, &offsets, a)
        );
        println!("{}", hexdump(&mem, a + 0xA0, 0x20));
    }
    if let Some(a) = sv_fail {
        println!(
            "\n=== StringValue (container read fails) {} ===",
            describe(&mem, &offsets, a)
        );
        println!("{}", hexdump(&mem, a + 0xA0, 0x10));
        if let Some(c) = ptr(&mem, a + 0xA0) {
            println!("container {c:#x}:");
            println!("{}", hexdump(&mem, c, 0x40));
            // try: [c] = data pointer, [c+8] = length?
            if let Some(d) = ptr(&mem, c) {
                println!("[c] as pointer -> {d:#x}; bytes there:");
                println!("{}", hexdump(&mem, d, 0x40));
            }
        }
    }

    // ---- 5. CFrameValue ----
    if let Some(a) = cfv {
        println!("\n=== CFrameValue {} ===", describe(&mem, &offsets, a));
        println!("{}", hexdump(&mem, a + 0xA0, 0x50));
        for off in (0xA0..0xC0).step_by(4) {
            if let Some((d01, d02, d12)) = ortho_ok(&mem, a + off) {
                println!("  orthonormal 3x3 @+{off:#x} (d01={d01:.4} d02={d02:.4} d12={d12:.4})");
            }
        }
        // also 4x4 identity-ish check at 0xA0
        let mut ident = true;
        for r in 0..4u64 {
            for c in 0..4u64 {
                let v = f32_at(&mem, a + 0xA0 + r * 16 + c * 4).unwrap_or(99.0);
                let expect = if r == c { 1.0 } else { 0.0 };
                if (v - expect).abs() > 0.01 {
                    ident = false;
                }
            }
        }
        println!("  4x4 @+0xA0 identity? {ident}");
    }

    // ---- 6. Player User subobject ----
    if let Some(pl) = players.first().copied() {
        println!(
            "\n=== Player User subobject {} ===",
            describe(&mem, &offsets, pl)
        );
        let userid = mem.read_u64(pl + 0xB8).ok();
        println!("userId u64@0xB8 = {userid:?}");
        if let Some(u) = ptr(&mem, pl + 0xA0) {
            println!("[pl+0xA0] = {u:#x}:");
            let mut buf = Vec::new();
            for off in (0..0x80).step_by(8) {
                match mem.read_u64(u + off) {
                    Ok(v) => buf.push((off, v)),
                    Err(_) => buf.push((off, u64::MAX)), // marker
                }
            }
            for (off, v) in &buf {
                let note = if *v == u64::MAX {
                    " <unreadable>"
                } else if Some(*v) == userid {
                    " == userId!"
                } else {
                    ""
                };
                println!("  +{off:#04x}: {v:#018x}{note}");
            }
        }
        // Team candidates
        for off in [0x2E0u64, 0x310, 0x2D8, 0x308] {
            match ptr(&mem, pl + off) {
                Some(t) => println!(
                    "  Team candidate @{off:#x} -> {}",
                    describe(&mem, &offsets, t)
                ),
                None => println!("  Team candidate @{off:#x} = null"),
            }
        }
    }

    // ---- 7. Humanoid byte cluster ----
    if let Some(h) = humanoids.first().copied() {
        println!(
            "\n=== Humanoid byte cluster {} ===",
            describe(&mem, &offsets, h)
        );
        let row = (0x1CD..0x1DC)
            .map(|o| {
                u8_at(&mem, h + o)
                    .map(|b| format!("{b:02x}"))
                    .unwrap_or_else(|| "??".into())
            })
            .collect::<Vec<_>>()
            .join(" ");
        println!("  0x1CD..0x1DC: {row}");
        println!(
            "  (dump: AutoRotate@1CD BreakJointsOnDeath@1D0 Jump@1D4 PlatformStand@1D5 RequiresNeck@1D6 UseJumpPower@1D9 Sit@1DB)"
        );
    }

    println!("\ndone.");
}
