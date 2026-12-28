//! Live probe: verify the FakeDataModel → DataModel resolution chain and the
//! name/class read chains against a running client.
//!
//! The offsets below are hardcoded on purpose — they mirror
//! `offsets/version-52ce6b53b208434f.json` (verified live 2026-12-28) so
//! this probe can confirm the reference layout independently of the loader.
//!
//! Run: `cargo run -p rbxkit-core --example probe`

use rbxkit_core::attach::Attachment;
use rbxkit_core::memory::{MemReader, Memory};

fn main() {
    let att = match Attachment::attach(None) {
        Ok(att) => att,
        Err(e) => {
            eprintln!("attach failed: {e}");
            std::process::exit(2);
        }
    };
    println!("pid          {}", att.pid);
    println!("module base  0x{:x}", att.module_base);
    println!("client       {}", att.client_version);
    if let Some(w) = &att.window {
        println!("window       {:?} [{}]", w.title, w.class_name);
    }

    let mem = Memory::new(att.handle());

    // Step 1: the static global pointer at base + FakeDataModel.Pointer.
    let rva = 0x940d350u64;
    let fake = match mem.read_u64(att.module_base + rva) {
        Ok(v) => {
            println!("[base + {rva:#x}]      = 0x{v:x}");
            v
        }
        Err(e) => {
            println!("[base + {rva:#x}]      = READ FAILED: {e}");
            return;
        }
    };

    // Step 2: FakeDataModel → real DataModel pointer.
    match mem.read_u64(fake + 0x1f8) {
        Ok(dm) => println!("[fake   + 0x1f8]      = 0x{dm:x}"),
        Err(e) => {
            println!("[fake   + 0x1f8]      = READ FAILED: {e}");
            return;
        }
    }

    // Step 3: sanity-read name/class of the resolved instance using the
    // committed offsets (name container chain, class descriptor chain).
    let dm_addr = mem.read_u64(fake + 0x1f8).unwrap_or(0);
    if dm_addr == 0 {
        return;
    }
    let name_container = mem.read_u64(dm_addr + 0x68).unwrap_or(0);
    let class_desc = mem.read_u64(dm_addr + 0x18).unwrap_or(0);
    println!("instance       0x{dm_addr:x}");
    println!("  name cont    0x{name_container:x}");
    if name_container >= 0x1000 {
        match mem.read_string(name_container) {
            Ok(s) => println!("  name         {s:?}"),
            Err(e) => println!("  name         FAILED: {e}"),
        }
    }
    println!("  class desc   0x{class_desc:x}");
    if class_desc >= 0x1000 {
        // Verified layout: [desc + 0x8] holds a *pointer* to the SSO string
        // object; the string itself lives at that pointer (double indirection).
        match mem.read_u64(class_desc + 0x8) {
            Ok(sptr) if sptr >= 0x1000 => match mem.read_string(sptr) {
                Ok(s) => println!("  class        {s:?}"),
                Err(e) => println!("  class        FAILED: {e}"),
            },
            Ok(sptr) => println!("  class        FAILED: string pointer 0x{sptr:x} looks bogus"),
            Err(e) => println!("  class        FAILED: {e}"),
        }
    }
}
