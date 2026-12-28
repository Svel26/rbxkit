//! probe23 — deep-dive the World struct around the FPDH candidates 0x28C/0x290.
//!
//! probe22 found -420.0 (the value the harness place sets) at World+0x28C and
//! -500.0 (Roblox's default FPDH) at World+0x290, while the offsets file claims
//! FPDH = World+0x290. This probe dumps the raw bytes around that region, tries
//! f64 interpretations, and scans a wide range for both values (f32 + f64) to
//! determine whether 0x28C and 0x290 are two distinct fields or one misread.

use rbxkit_core::attach::Attachment;
use rbxkit_core::datamodel;
use rbxkit_core::memory::{MemReader, Memory};
use rbxkit_core::offsets::{Offsets, PropertyOffset};

fn main() {
    let att = Attachment::attach(None).expect("attach");
    let mem = Memory::new(att.handle());
    let offsets = Offsets::from_file(
        &rbxkit_core::offsets::load(None, &att.client_version).expect("offsets"),
    );
    let dm = datamodel::find_data_model(&mem, &offsets, att.module_base).expect("datamodel");
    let ws = datamodel::resolve_path(&mem, &offsets, dm, "Workspace").expect("workspace");

    let world_off = match offsets.property("Workspace", "World") {
        Some(PropertyOffset::Direct(d)) => *d,
        other => {
            println!("Workspace.World not Direct: {other:?}");
            return;
        }
    };
    let world = mem.read_u64(ws + world_off).expect("world ptr");
    println!("World = 0x{world:x}");

    // Raw dump of World+0x270..0x2B0 as hex + u32 + f32 per 4-byte slot.
    println!("\nRaw dump World+0x270..0x2B0:");
    let mut buf = [0u8; 0x40];
    mem.read_bytes(world + 0x270, &mut buf).expect("dump read");
    for (i, chunk) in buf.chunks(4).enumerate() {
        let off = 0x270 + i as u64 * 4;
        let arr: [u8; 4] = chunk.try_into().unwrap();
        let u32v = u32::from_le_bytes(arr);
        let f32v = f32::from_le_bytes(arr);
        println!(
            "  +0x{off:03x}: {:02x} {:02x} {:02x} {:02x}   u32={u32v:#010x}  f32={f32v}",
            arr[0], arr[1], arr[2], arr[3]
        );
    }

    // f64 interpretation at the candidate offsets (in case FPDH is a double).
    println!("\nf64 views:");
    for off in [0x288u64, 0x28C, 0x290] {
        let mut b8 = [0u8; 8];
        match mem.read_bytes(world + off, &mut b8) {
            Ok(()) => {
                let f64v = f64::from_le_bytes(b8);
                println!("  +0x{off:03x}: f64={f64v}");
            }
            Err(e) => println!("  +0x{off:03x}: read failed ({e})"),
        }
    }

    // Wide scan 0x0..0x1000 for -420/-500 as both f32 and f64.
    let t420_f32 = (-420.0f32).to_bits();
    let t500_f32 = (-500.0f32).to_bits();
    let t420_f64 = (-420.0f64).to_bits();
    let t500_f64 = (-500.0f64).to_bits();
    let mut hits: Vec<(u64, &str)> = vec![];
    let mut off = 0u64;
    let mut b4 = [0u8; 4];
    let mut b8 = [0u8; 8];
    while off < 0x1000 {
        if mem.read_bytes(world + off, &mut b4).is_ok() {
            let raw = u32::from_le_bytes(b4);
            if raw == t420_f32 {
                hits.push((off, "f32 -420"));
            }
            if raw == t500_f32 {
                hits.push((off, "f32 -500"));
            }
        }
        if mem.read_bytes(world + off, &mut b8).is_ok() {
            let raw = u64::from_le_bytes(b8);
            if raw == t420_f64 {
                hits.push((off, "f64 -420"));
            }
            if raw == t500_f64 {
                hits.push((off, "f64 -500"));
            }
        }
        off += 4;
    }
    println!("\nWide scan (World+0x0..0x1000) — all -420/-500 hits:");
    if hits.is_empty() {
        println!("  (none)");
    }
    for (off, kind) in &hits {
        println!("  +0x{off:03x}: {kind}");
    }
}
