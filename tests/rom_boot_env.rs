#![cfg(feature = "bios")]
//! Optional: boot a real BIOS ROM you supply. Skipped unless `X86RM_BIOS_ROM` names a file.
//!
//! ```text
//! X86RM_BIOS_ROM=/path/to/GLABIOS_0.4.2_8X.ROM cargo test --features bios --release --test rom_boot_env -- --nocapture
//! ```
//!
//! The ROM is never part of this repository (GLaBIOS is GPLv3). Expectation: POST runs without a
//! CPU fault (invalid opcode, unsupported feature) and writes something to the CGA text screen.
//! `X86RM_BIOS_EXPECT` (optional) names a string that must appear on that screen.
use x86_realmode::bios::{load_rom, protect_rom_flat, reset, PcBus};
use x86_realmode::{flags, CpuModel, FlatMemory, Machine, Memory, NullIo, Stop};

fn screen(m: &mut Machine<FlatMemory, PcBus<NullIo>>) -> String {
    let mut out = String::new();
    for row in 0..25u32 {
        let line: String = (0..80u32)
            .map(|c| match m.mem.read_u8(0xB8000 + (row * 80 + c) * 2) {
                b @ 0x20..=0x7E => b as char,
                _ => ' ',
            })
            .collect();
        if !line.trim().is_empty() {
            out += line.trim_end();
            out.push('\n');
        }
    }
    out
}

#[test]
fn real_bios_rom_posts() {
    let Ok(path) = std::env::var("X86RM_BIOS_ROM") else {
        eprintln!("X86RM_BIOS_ROM not set: skipping");
        return;
    };
    let image = std::fs::read(&path).expect("read ROM");
    let mut m = Machine::new(CpuModel::I8086, FlatMemory::new(), PcBus::new(NullIo));
    let info = load_rom(&mut m, &image, None).expect("load ROM");
    protect_rom_flat(&mut m, &info);
    reset(&mut m);
    let mut last = 0u64;
    let mut stop = Stop::InstructionLimit;
    while m.instructions < 5_000_000 {
        let s = m.run(&mut (), 200);
        let mut dc = m.cycles - last;
        last = m.cycles;
        if s == Stop::Halted {
            dc += 4000;
        }
        if let Some(v) = m.io.clock(dc) {
            m.raise_irq(v);
        }
        match s {
            Stop::InstructionLimit => {}
            Stop::Halted if m.cpu.flags & flags::IF != 0 => {}
            other => {
                stop = other;
                break;
            }
        }
    }
    let text = screen(&mut m);
    eprintln!("stop: {stop}, {} instructions\n{text}", m.instructions);
    assert!(
        !matches!(
            stop,
            Stop::InvalidOpcode { .. } | Stop::Unsupported { .. } | Stop::UnhandledInterrupt { .. }
        ),
        "CPU fault: {stop}"
    );
    assert!(!text.is_empty(), "nothing on the CGA screen");
    if let Ok(expect) = std::env::var("X86RM_BIOS_EXPECT") {
        assert!(text.contains(&expect), "screen lacks {expect:?}");
    }
}
