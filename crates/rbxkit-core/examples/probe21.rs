//! probe21 — why does `Workspace.CurrentCamera` partial-read at 0x300000014?
//!
//! Dumps: Workspace address, the raw u64 at +0x4D0, and a step-by-step walk
//! of the class chain of whatever pointer comes back, with per-read errors.
//! Also tries CurrentCamera ±0x10 around the verified offset.

use rbxkit_core::attach::Attachment;
use rbxkit_core::datamodel;
use rbxkit_core::memory::{MemReader, Memory};
use rbxkit_core::offsets::Offsets;

fn main() {
    let att = Attachment::attach(None).expect("attach");
    let mem = Memory::new(att.handle());
    let offsets = Offsets::from_file(
        &rbxkit_core::offsets::load(None, &att.client_version).expect("offsets"),
    );
    let dm = datamodel::find_data_model(&mem, &offsets, att.module_base).expect("datamodel");
    let ws = datamodel::resolve_path(&mem, &offsets, dm, "Workspace").expect("workspace");
    println!("data_model = 0x{:x}", dm);
    println!("workspace  = 0x{:x}", ws);

    // Scan +0x4C0..+0x4E0 for pointer-ish values; the camera should be one.
    for delta in 0x4C0..=0x4E0 {
        match mem.read_u64(ws + delta) {
            Ok(v) if v >= 0x1000 => {
                let class = datamodel::read_class(&mem, &offsets, v).unwrap_or_else(|e| {
                    println!("  +0x{delta:x}: 0x{v:x}  (class read failed: {e})");
                    "?".into()
                });
                let name = datamodel::read_name(&mem, &offsets, v).unwrap_or_default();
                println!("  +0x{delta:x}: 0x{v:x}  {class} \"{name}\"");
            }
            Ok(v) => println!("  +0x{delta:x}: 0x{v:x}  (not a pointer)"),
            Err(e) => println!("  +0x{delta:x}: READ FAILED — {e}"),
        }
    }
}
