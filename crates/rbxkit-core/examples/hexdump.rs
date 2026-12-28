//! Hexdump probe: dump live memory at an address and scan the surrounding
//! region for an ASCII needle (default: "DataModel").
//!
//! Run: `cargo run -p rbxkit-core --example hexdump -- <addr> <len> [needle]`

use rbxkit_core::attach::Attachment;
use rbxkit_core::memory::{MemReader, Memory};

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let att = Attachment::attach(None).expect("attach");
    let mem = Memory::new(att.handle());

    let addr: u64 = args
        .get(1)
        .and_then(|a| u64::from_str_radix(a.trim_start_matches("0x"), 16).ok())
        .unwrap_or(0x7ff7a77c2a00);
    let len: usize = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(0x80);

    let mut buf = vec![0u8; len];
    mem.read_bytes(addr, &mut buf).expect("read");
    for (i, chunk) in buf.iter().enumerate() {
        if i % 16 == 0 {
            print!("\n{:016x}  ", addr + i as u64);
        }
        print!("{chunk:02x} ");
        if i % 16 == 15 {
            let start = i - 15;
            let ascii: String = buf[start..=i]
                .iter()
                .map(|&c| if c.is_ascii_graphic() { c as char } else { '.' })
                .collect();
            println!("  {ascii}");
        }
    }
    println!();

    // Also: scan a wider region for ASCII "DataModel" to locate the real name.
    let wide = 0x2000usize;
    let mut buf2 = vec![0u8; wide];
    let scan_from = addr.saturating_sub(0x1000);
    if mem.read_bytes(scan_from, &mut buf2).is_ok() {
        let needle: Vec<u8> = args
            .get(3)
            .map(|s| s.clone().into_bytes())
            .unwrap_or_else(|| b"DataModel".to_vec());
        let mut hits = Vec::new();
        for i in 0..buf2.len().saturating_sub(needle.len()) {
            if buf2[i..i + needle.len()] == needle {
                hits.push(scan_from + i as u64);
            }
        }
        println!(
            "{:?} occurrences near {scan_from:#x}:",
            String::from_utf8_lossy(&needle)
        );
        for h in hits.iter().take(10) {
            println!("  {h:#x}");
        }
        if hits.is_empty() {
            println!("  (none)");
        }
    }
}
