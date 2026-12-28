//! probe22 — verify Workspace.FallenPartsDestroyHeight via the World subobject.
//!
//! The harness place sets FPDH = -420 in Edit mode (call verified by a
//! successful Luau return), but `rbx get` reads -500. FPDH is a via-property:
//! `[ws + Workspace.World] -> World`, then `World + 0x290`. This probe
//! prints the offsets-file entries, follows the chain, and scans the World
//! struct for both -420.0 and -500.0 to locate the true field.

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
    println!("workspace = 0x{ws:x}");

    // What does the offsets file claim?
    let world_prop = offsets.property("Workspace", "World");
    let fpdh_prop = offsets.property("Workspace", "FallenPartsDestroyHeight");
    println!("offsets: Workspace.World = {:?}", world_prop);
    println!(
        "offsets: Workspace.FallenPartsDestroyHeight = {:?}",
        fpdh_prop
    );

    let world_off = match world_prop {
        Some(PropertyOffset::Direct(d)) => *d,
        other => {
            println!("World is not a Direct offset: {other:?}");
            return;
        }
    };
    let fpdh_off = match fpdh_prop {
        Some(PropertyOffset::Via { offset, via }) => {
            println!("FPDH via '{via}' at +0x{offset:x}");
            *offset
        }
        other => {
            println!("FPDH is not a Via offset: {other:?}");
            return;
        }
    };

    // Follow the via chain exactly as props.rs does: the slot at ws+world_off
    // holds the World pointer; ONE deref yields the subobject base.
    let world = mem.read_u64(ws + world_off).expect("world ptr read");
    if world < 0x1000 {
        println!("World pointer is null-ish: 0x{world:x}");
        return;
    }
    println!("World subobject = 0x{world:x}");

    // Current value at the claimed offset.
    let mut buf = [0u8; 4];
    mem.read_bytes(world + fpdh_off, &mut buf)
        .expect("fpdh read");
    println!("FPDH @World+0x{fpdh_off:x} = {}", f32::from_le_bytes(buf));

    // Scan World+0x0..0x800 for -420.0 and -500.0 (f32 bit patterns).
    let t420 = (-420.0f32).to_bits();
    let t500 = (-500.0f32).to_bits();
    let mut hits420: Vec<u64> = vec![];
    let mut hits500: Vec<u64> = vec![];
    let mut off = 0u64;
    while off < 0x800 {
        match mem.read_bytes(world + off, &mut buf) {
            Ok(()) => {
                let raw = u32::from_le_bytes(buf);
                if raw == t420 {
                    hits420.push(off);
                }
                if raw == t500 {
                    hits500.push(off);
                }
            }
            Err(_) => {
                println!("scan stopped at +0x{off:x} (unreadable)");
                break;
            }
        }
        off += 4;
    }
    println!("-420.0 found at: {hits420:?}");
    println!("-500.0 found at: {hits500:?}");
}
