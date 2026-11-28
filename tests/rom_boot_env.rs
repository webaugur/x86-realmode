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
use x86_realmode::bios::{load_option_rom, load_rom, protect_rom_flat, reset, PcBus};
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

fn run_slices(m: &mut Machine<FlatMemory, PcBus<NullIo>>, budget: u64) -> Stop {
    let mut last = 0u64;
    let mut stop = Stop::InstructionLimit;
    while m.instructions < budget {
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
    stop
}

fn load(m: &mut Machine<FlatMemory, PcBus<NullIo>>, path: &str) {
    let image = std::fs::read(path).expect("read ROM");
    let info = load_rom(m, &image, None).expect("load ROM");
    protect_rom_flat(m, &info);
}

#[test]
fn real_bios_rom_posts() {
    let Ok(path) = std::env::var("X86RM_BIOS_ROM") else {
        eprintln!("X86RM_BIOS_ROM not set: skipping");
        return;
    };
    let mut m = Machine::new(CpuModel::I8086, FlatMemory::new(), PcBus::new(NullIo));
    load(&mut m, &path);
    reset(&mut m);
    let stop = run_slices(&mut m, 5_000_000);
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

/// The ROM's own option ROM scan finds an option ROM placed with `load_option_rom`, calls its
/// init at `seg:0003`, and the ROM's INT 19h bootstrap then lands in the handler the option ROM
/// installed (as an MS-DOS ROM-disk option ROM would).
#[test]
fn real_bios_rom_runs_option_rom_and_hooked_int19() {
    let Ok(path) = std::env::var("X86RM_BIOS_ROM") else {
        eprintln!("X86RM_BIOS_ROM not set: skipping");
        return;
    };
    let mut m = Machine::new(CpuModel::I8086, FlatMemory::new(), PcBus::new(NullIo));
    load(&mut m, &path);
    let mut rom = vec![0u8; 512];
    rom[..3].copy_from_slice(&[0x55, 0xAA, 1]);
    // init at 0003: hook INT 19h -> 0000:0012, far return
    let init = [
        0x31, 0xC0, 0x8E, 0xD8, 0xC7, 0x06, 0x64, 0x00, 0x12, 0x00, 0x8C, 0x0E, 0x66, 0x00, 0xCB,
    ];
    rom[3..3 + init.len()].copy_from_slice(&init);
    // handler at 0012: xor ax,ax ; mov ds,ax ; mov word [0500h],0DEADh ; hlt
    rom[0x12..0x12 + 11].copy_from_slice(&[0x31, 0xC0, 0x8E, 0xD8, 0xC7, 0x06, 0x00, 0x05, 0xAD, 0xDE, 0xF4]);
    let sum = rom[..511].iter().fold(0u8, |a, b| a.wrapping_add(*b));
    rom[511] = 0u8.wrapping_sub(sum);
    assert_eq!(load_option_rom(&mut m, &rom, None), Ok(0xC800));
    reset(&mut m);
    let stop = run_slices(&mut m, 5_000_000);
    eprintln!("stop: {stop}\n{}", screen(&mut m));
    // HLT with IF set keeps waiting for interrupts, so this ends on the instruction budget
    assert!(matches!(stop, Stop::InstructionLimit | Stop::Halted));
    assert_eq!(m.mem.read_u8(0x500), 0xAD);
    assert_eq!(m.mem.read_u8(0x501), 0xDE);
}
