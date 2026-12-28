//! Probe 20: print raw Primitive flag bytes for curated parts so Anchored and
//! CanCollide candidates can be read directly (no oracle ambiguity).
//!
//! Run: `cargo run -p rbxkit-core --example probe20 -- <pid>`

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
fn name_of(mem: &Memory, offsets: &Offsets, addr: u64) -> String {
    datamodel::read_name(mem, offsets, addr).unwrap_or_default()
}

fn flagbytes(mem: &Memory, part: u64) -> String {
    let Some(p) = ptr(mem, part + 0x178) else {
        return "no-prim".into();
    };
    let b = |o: u64| u8_at(mem, p + o).unwrap_or(0xff);
    format!(
        "0x1b0={:02x} 0x1bd={:02x} 0x1be={:02x} 0x1bf={:02x} | inst0x11f={:02x} inst0x120={:02x}",
        b(0x1b0),
        b(0x1bd),
        b(0x1be),
        b(0x1bf),
        u8_at(mem, part + 0x11f).unwrap_or(0xff),
        u8_at(mem, part + 0x120).unwrap_or(0xff),
    )
}

fn main() {
    let pid: Option<u32> = std::env::args().nth(1).and_then(|a| a.parse().ok());
    let att = Attachment::attach(pid).expect("attach");
    let mem = Memory::new(att.handle());
    let file =
        rbxkit_core::offsets::load(None, &att.client_version).expect("offset file for client");
    let offsets = Offsets::from_file(&file);
    let dm = datamodel::find_data_model(&mem, &offsets, att.module_base).expect("datamodel");
    println!("dm = {dm:#x}  client = {}", att.client_version);

    let mut ws = None;
    datamodel::search(&mem, &offsets, dm, 500_000, &mut |class, _n, addr| {
        if class == "Workspace" && ws.is_none() {
            ws = Some(addr);
        }
        false
    })
    .expect("ws");
    let ws = ws.unwrap();

    // curated parts by name
    let want = [
        "Baseplate",
        "Tower Spawn",
        "Filler",
        "Sensor",
        "Hitbox",
        "WebHit",
        "Webbed",
        "Water",
        "Plane",
        "Banner",
    ];
    println!("\n=== workspace parts (by name) ===");
    let mut seen: std::collections::BTreeMap<String, u64> = Default::default();
    datamodel::search(&mem, &offsets, ws, 500_000, &mut |class, name, addr| {
        if (class == "Part" || class == "MeshPart")
            && want.contains(&name)
            && !seen.contains_key(name)
        {
            seen.insert(name.to_string(), addr);
        }
        false
    })
    .ok();
    for (name, addr) in seen.iter() {
        println!("  {:14} {}", name, flagbytes(&mem, *addr));
    }

    // one player character: Head + HumanoidRootPart + a limb
    println!("\n=== first player character parts ===");
    let mut player = None;
    datamodel::search(&mem, &offsets, dm, 500_000, &mut |class, _n, addr| {
        if class == "Player" && player.is_none() {
            player = Some(addr);
        }
        false
    })
    .ok();
    if let Some(pl) = player {
        let pname = name_of(&mem, &offsets, pl);
        if let Some(chr) = ptr(&mem, pl + 0x2d0) {
            println!("  player={pname}");
            let mut count = 0;
            datamodel::search(&mem, &offsets, chr, 50_000, &mut |class, name, addr| {
                if (class == "Part" || class == "MeshPart") && count < 6 {
                    println!("  {name:18} {}", flagbytes(&mem, addr));
                    count += 1;
                }
                false
            })
            .ok();
        }
    }

    println!("\ndone.");
}
