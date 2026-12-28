//! Probe 19: isolate CanCollide (and confirm Anchored) with strict oracles.
//!
//!   COLLIDE_TRUE  = Player.Character parts + Baseplate/struct
//!   COLLIDE_FALSE = name-heuristic non-colliders (sensor/hitbox/trigger/wall/...)
//!   ANCHOR_TRUE   = Baseplate/struct ; ANCHOR_FALSE = Player.Character parts
//!
//! Wide mechanical bit scan: prim+0x100..0x280, inst+0x000..0x300.
//! A bit is reported only when one group is 100% one value and the other 100%
//! the opposite value.
//!
//! Run: `cargo run -p rbxkit-core --example probe19 -- <pid>`

use rbxkit_core::attach::Attachment;
use rbxkit_core::datamodel;
use rbxkit_core::memory::{MemReader, Memory};
use rbxkit_core::offsets::Offsets;
use std::collections::HashSet;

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
#[allow(dead_code)]
fn name_of(mem: &Memory, offsets: &Offsets, addr: u64) -> String {
    datamodel::read_name(mem, offsets, addr).unwrap_or_default()
}
#[allow(dead_code)]
fn parent_of(mem: &Memory, offsets: &Offsets, addr: u64) -> Option<u64> {
    ptr(mem, addr + offsets.parent.unwrap_or(0x60))
}
#[allow(dead_code)]
fn looks_noncollide(name: &str) -> bool {
    let n = name.to_lowercase();
    [
        "sensor",
        "hitbox",
        "trigger",
        "wall",
        "invisible",
        "forcefield",
        "decal",
        "water",
        "webbed",
        "webhit",
        "ghost",
        "detector",
        "touch",
        "proximity",
    ]
    .iter()
    .any(|k| n.contains(k))
}

#[allow(clippy::too_many_arguments)] // probe helper: region + range + label kept explicit
fn bit_scan(
    mem: &Memory,
    a: &[u64],
    b: &[u64],
    region: &str,
    is_prim: bool,
    lo: u64,
    hi: u64,
    label: &str,
) {
    let get = |x: &u64, off: u64| -> u8 {
        let base = if is_prim {
            ptr(mem, *x + 0x178).unwrap_or(0)
        } else {
            *x
        };
        if base == 0 {
            0xff
        } else {
            u8_at(mem, base + off).unwrap_or(0xff)
        }
    };
    for off in lo..hi {
        for bit in 0..8 {
            let av: HashSet<u8> = a.iter().map(|x| (get(x, off) >> bit) & 1).collect();
            let bv: HashSet<u8> = b.iter().map(|x| (get(x, off) >> bit) & 1).collect();
            if av.len() == 1 && bv.len() == 1 && av.iter().next() != bv.iter().next() {
                println!(
                    "  {label}: {region}+{off:#05x} bit{bit}: A={} B={}",
                    av.iter().next().unwrap(),
                    bv.iter().next().unwrap()
                );
            }
        }
    }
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

    // char parts (unanchored + collide)
    let mut players: Vec<u64> = Vec::new();
    datamodel::search(&mem, &offsets, dm, 500_000, &mut |class, _n, addr| {
        if class == "Player" && players.len() < 8 {
            players.push(addr);
        }
        false
    })
    .ok();
    let mut char_parts: Vec<u64> = Vec::new();
    for pl in &players {
        if let Some(chr) = ptr(&mem, *pl + 0x2d0) {
            datamodel::search(&mem, &offsets, chr, 50_000, &mut |class, _n, addr| {
                if (class == "Part" || class == "MeshPart") && char_parts.len() < 200 {
                    char_parts.push(addr);
                }
                false
            })
            .ok();
        }
    }

    // struct parts (anchored + collide): ONLY curated high-confidence names
    let mut struct_parts: Vec<u64> = Vec::new();
    datamodel::search(&mem, &offsets, ws, 500_000, &mut |class, name, addr| {
        if (class == "Part" || class == "MeshPart")
            && matches!(name, "Baseplate" | "Tower Spawn" | "Filler")
            && struct_parts.len() < 60
        {
            struct_parts.push(addr);
        }
        false
    })
    .ok();

    // non-collide: ONLY exact high-confidence non-collider names
    let nc_exact = ["Sensor", "Hitbox", "WebHit", "Webbed"];
    let mut nc_parts: Vec<u64> = Vec::new();
    datamodel::search(&mem, &offsets, ws, 500_000, &mut |class, name, addr| {
        if (class == "Part" || class == "MeshPart")
            && nc_exact.contains(&name)
            && nc_parts.len() < 60
        {
            nc_parts.push(addr);
        }
        false
    })
    .ok();

    println!(
        "char={} struct={} noncollide-cands={}",
        char_parts.len(),
        struct_parts.len(),
        nc_parts.len()
    );

    // group A = char+struct (collide true), group B = nc (collide false)
    let mut collide_true: Vec<u64> = char_parts.clone();
    collide_true.extend(struct_parts.iter().copied());
    // anchored-true = struct ; anchored-false = char
    let anchor_true = &struct_parts;
    let anchor_false = &char_parts;

    println!("\n=== CanCollide: collide-true char+struct vs noncollide[name] ===");
    bit_scan(
        &mem,
        &collide_true,
        &nc_parts,
        "prim",
        true,
        0x100,
        0x280,
        "collide",
    );
    bit_scan(
        &mem,
        &collide_true,
        &nc_parts,
        "inst",
        false,
        0x000,
        0x300,
        "collide",
    );

    println!("\n=== Anchored: struct(true) vs char(false) ===");
    bit_scan(
        &mem,
        anchor_true,
        anchor_false,
        "prim",
        true,
        0x100,
        0x280,
        "anchor",
    );
    bit_scan(
        &mem,
        anchor_true,
        anchor_false,
        "inst",
        false,
        0x000,
        0x300,
        "anchor",
    );

    println!("\n=== Anchored: struct(true) vs nc[assume anchored] ===");
    bit_scan(
        &mem,
        anchor_true,
        &nc_parts,
        "prim",
        true,
        0x100,
        0x280,
        "anchor-nc",
    );

    // CanCollide cross-check: struct(anchored+collide) vs nc(anchored+no-collide)
    println!("\n=== CanCollide: struct(collide) vs nc(no-collide), both anchored ===");
    bit_scan(
        &mem,
        anchor_true,
        &nc_parts,
        "prim",
        true,
        0x100,
        0x280,
        "cc",
    );
    bit_scan(
        &mem,
        anchor_true,
        &nc_parts,
        "inst",
        false,
        0x000,
        0x300,
        "cc",
    );

    println!("\ndone.");
}
