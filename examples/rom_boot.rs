//! Boot a real BIOS ROM image (for example a GLaBIOS build) on the emulated PC.
//!
//! ```text
//! cargo run --release --features bios --example rom_boot -- PATH/TO/BIOS.ROM [--budget N] [--sw1 HEX] [--sw2 HEX]
//! ```
//!
//! The ROM is a runtime file you provide; this crate never contains or downloads one (GLaBIOS is
//! GPLv3). The ROM is mapped at the top of the 1 MiB space, the CPU is reset to `F000:FFF0`, and
//! the motherboard chips from [`x86_realmode::bios::PcBus`] answer on the I/O bus. The example
//! feeds the PIT and raises IRQ 0 at the programmed rate, prints the POST codes written to
//! port 80h, any I/O ports the ROM touched that no device claims, how the run ended, and the text
//! screen (CGA memory at B8000).
use std::collections::BTreeMap;
use x86_realmode::bios::{load_rom, protect_rom_flat, reset, PcBus};
use x86_realmode::{flags, CpuModel, FlatMemory, IoBus, Machine, Memory, Stop};

/// Logs ports that no device claims; reads float high.
#[derive(Default)]
struct LogIo {
    seen: BTreeMap<u16, (u32, u32)>,
}
impl IoBus for LogIo {
    fn in8(&mut self, port: u16) -> u8 {
        self.seen.entry(port).or_default().0 += 1;
        0xFF
    }
    fn out8(&mut self, port: u16, _val: u8) {
        self.seen.entry(port).or_default().1 += 1;
    }
}

fn main() {
    let mut args = std::env::args().skip(1);
    let Some(path) = args.next() else {
        eprintln!("usage: rom_boot BIOS.ROM [--budget N] [--sw1 HEX] [--sw2 HEX]");
        std::process::exit(2);
    };
    let mut budget: u64 = 50_000_000;
    let (mut sw1, mut sw2) = (0x2Fu8, 0x0Fu8);
    while let Some(a) = args.next() {
        let v = args.next().unwrap_or_default();
        match a.as_str() {
            "--budget" => budget = v.parse().expect("number"),
            "--sw1" => sw1 = u8::from_str_radix(&v, 16).expect("hex"),
            "--sw2" => sw2 = u8::from_str_radix(&v, 16).expect("hex"),
            _ => panic!("unknown option {a}"),
        }
    }
    let image = std::fs::read(&path).expect("read ROM");
    let mut bus = PcBus::new(LogIo::default());
    bus.set_switches(sw1, sw2);
    let mut m = Machine::new(CpuModel::I8086, FlatMemory::new(), bus);
    let info = load_rom(&mut m, &image, None).expect("load ROM");
    protect_rom_flat(&mut m, &info);
    println!(
        "ROM {} bytes at {:05X}, checksum {} (sum {:02X})",
        info.len,
        info.base,
        if info.checksum_ok { "ok" } else { "not zero" },
        info.sum
    );
    reset(&mut m);

    let mut timer_acc = 0u32;
    let mut last_cycles = 0u64;
    let end;
    loop {
        let s = m.run(&mut (), 20_000);
        // feed the PIT (clock = CPU clock / 4) and raise IRQ 0 per programmed period
        let mut dc = m.cycles - last_cycles;
        last_cycles = m.cycles;
        if matches!(s, Stop::Halted) {
            dc += 4000; // time passes while halted
        }
        let ticks = (dc / 4) as u32;
        m.io.pit.advance(ticks);
        let period = match m.io.pit.reload(0) {
            0 => 65536,
            n => n as u32,
        };
        timer_acc += ticks;
        while timer_acc >= period {
            timer_acc -= period;
            m.io.raise_timer_irq();
        }
        if let Some(v) = m.io.poll_irq() {
            m.raise_irq(v);
        }
        match s {
            Stop::InstructionLimit => {}
            Stop::Halted if m.cpu.flags & flags::IF != 0 => {}
            other => {
                end = other;
                break;
            }
        }
        if m.instructions >= budget {
            end = Stop::InstructionLimit;
            break;
        }
    }
    println!(
        "stopped: {end} after {} instructions at {:04X}:{:04X}",
        m.instructions,
        m.cpu.cs(),
        m.cpu.ip
    );
    let codes: Vec<String> = m.io.post_codes.iter().map(|c| format!("{c:02X}")).collect();
    println!(
        "POST codes (port 80h): {}",
        if codes.is_empty() {
            "none".into()
        } else {
            codes.join(" ")
        }
    );
    let mut ports = String::new();
    for (p, (r, w)) in &m.io.fallback.seen {
        ports += &format!(" {p:03X}(r{r}/w{w})");
    }
    println!(
        "unclaimed ports:{}",
        if ports.is_empty() { " none".into() } else { ports }
    );
    println!("---- screen (B800:0000) ----");
    for row in 0..25u32 {
        let line: String = (0..80u32)
            .map(|c| {
                let b = m.mem.read_u8(0xB8000 + (row * 80 + c) * 2);
                if (0x20..0x7F).contains(&b) {
                    b as char
                } else {
                    ' '
                }
            })
            .collect();
        if !line.trim().is_empty() {
            println!("{}", line.trim_end());
        }
    }
}
