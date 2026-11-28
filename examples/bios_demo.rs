//! HLE BIOS demo: a tiny 8086 `.COM` program (see `bios_demo.asm`) reads the COM1 base address
//! from the BIOS Data Area at `0040:0000`, calls INT 11h and prints both with INT 10h teletype.
//! Everything it touches is provided by the Rust BIOS (`Bios::install` + services).
//!
//! ```text
//! cargo run --features bios --example bios_demo [-- 3F8]    # optional COM1 base override
//! ```
use x86_realmode::bios::layout::STOP_EXIT;
use x86_realmode::bios::{BasicHost, Bios, BiosConfig};
use x86_realmode::{loader, CpuModel, FlatMemory, Machine, NullIo, Stop};

fn main() {
    let com1 = std::env::args()
        .nth(1)
        .map(|s| u16::from_str_radix(&s, 16).expect("hex port"))
        .unwrap_or(0x3F8);
    let cfg = BiosConfig {
        com: [com1, 0x2F8, 0, 0],
        ..Default::default()
    };
    let mut m = Machine::new(CpuModel::I8086, FlatMemory::new(), NullIo);
    let mut bios = Bios::new(BasicHost::new(), cfg);
    bios.init(&mut m);

    let program = include_bytes!("bios_demo.com");
    loader::load_com(&mut m, program, 0x0800, b"").expect("load");
    let stop = m.run(&mut bios, 100_000);
    print!("{}", String::from_utf8_lossy(&bios.host.console));
    assert_eq!(stop, Stop::Host(STOP_EXIT), "program ended with INT 20h");
    println!(
        "({} instructions; the same text is in video RAM at B800:0000)",
        m.instructions
    );
}
