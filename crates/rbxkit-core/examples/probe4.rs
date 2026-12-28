//! Probe 4: identify every u64 slot in the instance header by resolving the
//! target's name and class (if it happens to be an instance).
//!
//! Run: `cargo run -p rbxkit-core --example probe4`

use rbxkit_core::attach::Attachment;
use rbxkit_core::memory::{MemReader, Memory};

fn looks_like_heap(v: u64) -> bool {
    (0x1000..0x8000_0000_0000).contains(&v)
}

/// Read name via [obj+0x68] -> container SSO (verified working).
fn try_name(mem: &Memory, addr: u64) -> String {
    mem.read_u64(addr + 0x68)
        .ok()
        .filter(|c| *c >= 0x1000)
        .and_then(|c| mem.read_string(c).ok())
        .unwrap_or_default()
}

/// Read class via [obj+0x18] -> descriptor -> [+8] -> string object SSO.
fn try_class(mem: &Memory, addr: u64) -> String {
    let desc = match mem.read_u64(addr + 0x18) {
        Ok(d) if (0x1000..0x8000_0000_0000).contains(&d) => d,
        _ => return String::new(),
    };
    let sptr = match mem.read_u64(desc + 0x8) {
        Ok(s) if s >= 0x1000 => s,
        _ => return String::new(),
    };
    mem.read_string(sptr).unwrap_or_default()
}

fn identify(mem: &Memory, addr: u64) -> String {
    // Does `addr` look like the start of an instance? (class resolves)
    let class = try_class(mem, addr);
    let name = try_name(mem, addr);
    if class.is_empty() && name.is_empty() {
        "-".to_string()
    } else {
        format!("name={name:?} class={class:?}")
    }
}

fn main() {
    let att = Attachment::attach(None).expect("attach");
    let mem = Memory::new(att.handle());
    let fake = mem.read_u64(att.module_base + 0x940d350).unwrap();
    let dm = mem.read_u64(fake + 0x1f8).unwrap();
    println!("dm = {dm:#x}\n");

    // Header slot table: offset -> value -> interpretation.
    let mut buf = vec![0u8; 0xc0];
    mem.read_bytes(dm, &mut buf).unwrap();
    println!("{:<6} {:<18} target identity / ascii", "off", "value");
    for off in (0..buf.len()).step_by(8) {
        let mut o = [0u8; 8];
        o.copy_from_slice(&buf[off..off + 8]);
        let v = u64::from_le_bytes(o);
        let ascii: String = buf[off..off + 8]
            .iter()
            .map(|&c| if c.is_ascii_graphic() { c as char } else { '.' })
            .collect();
        let note = if looks_like_heap(v) {
            let id = identify(&mem, v);
            // Also: if the target itself contains a pointer array, note it.
            if id == "-" {
                format!("(not an instance) ascii={ascii:?}")
            } else {
                id
            }
        } else {
            format!("(scalar) {v} ascii={ascii:?}")
        };
        println!("{off:#04x}   {v:#018x}   {note}");
    }

    // The three objects right after [dm+0x70]: identify them.
    println!("\nObjects at [[dm+0x70]+i*8] for i in 0..8:");
    let arr = mem.read_u64(dm + 0x70).unwrap();
    for i in 0..8 {
        let v = mem.read_u64(arr + i * 8).unwrap_or(0);
        if v == 0 || !looks_like_heap(v) {
            println!("  [{i}] {v:#x}  (stop)");
            break;
        }
        println!("  [{i}] {v:#x}  {}", identify(&mem, v));
    }
}
