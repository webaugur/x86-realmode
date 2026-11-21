//! Trace an x86 code fragment instruction by instruction.
//!
//! ```text
//! # the bundled EMP-30 27C256 read routine, with native LPT_WRITE/LPT_READ hooks
//! cargo run --example trace_fragment --features disasm
//! cargo run --example trace_fragment --features disasm -- --trace 200
//!
//! # any raw blob: load at SEG:OFF and call it (far by default, --near for RET-terminated code)
//! cargo run --example trace_fragment --features disasm -- blob.bin 2000:6100 [--near] [--max N] [--trace N]
//! ```
//!
//! Without `--features disasm` the trace shows CS:IP and registers only.

use std::path::PathBuf;
use x86_realmode::{CpuModel, FlatMemory, HookAction, Hooks, IntAction, IoBus, Machine, Return, Stop};

/// I/O bus that prints every access and reads back 0xFF.
#[derive(Default)]
struct LogIo {
    quiet: bool,
}
impl IoBus for LogIo {
    fn in8(&mut self, port: u16) -> u8 {
        if !self.quiet {
            println!("        IN  {port:04X} -> FF");
        }
        0xFF
    }
    fn out8(&mut self, port: u16, v: u8) {
        if !self.quiet {
            println!("        OUT {port:04X} <- {v:02X}");
        }
    }
}

type M = Machine<FlatMemory, LogIo>;

struct Tracer {
    left: u64,
    emp30: bool,
    addr: u8,
    ops: Vec<String>,
}

fn line(m: &mut M) -> String {
    #[cfg(feature = "disasm")]
    {
        x86_realmode::disasm::trace_line(m)
    }
    #[cfg(not(feature = "disasm"))]
    {
        let c = &m.cpu;
        format!(
            "{:04X}:{:04X}  AX={:04X} BX={:04X} CX={:04X} DX={:04X} SI={:04X} DI={:04X} SP={:04X} FL={:04X}",
            c.cs(),
            c.ip,
            c.ax(),
            c.bx(),
            c.cx(),
            c.dx(),
            c.si(),
            c.di(),
            c.sp(),
            c.flags & 0xFFFF
        )
    }
}

impl Hooks<FlatMemory, LogIo> for Tracer {
    fn trace(&mut self, m: &mut M) {
        if self.left == 0 {
            m.trace = false;
            m.io.quiet = true;
            println!("        ... (trace limit reached, still running)");
            return;
        }
        self.left -= 1;
        println!("{}", line(m));
    }
    fn trap(&mut self, m: &mut M, _cs: u16, ip: u16) -> HookAction {
        if !self.emp30 {
            return HookAction::Execute;
        }
        // Native replacements for EMP30.EXE's link routines (see the EMP-30 notes, section 3).
        match ip {
            0x1100 => {
                let (reg, data) = (m.cpu.al(), m.cpu.ah());
                if reg == 0x52 {
                    self.addr = data;
                }
                self.ops.push(format!("W({reg:02X},{data:02X})"));
                if m.trace {
                    println!("        [native] LPT_WRITE reg={reg:02X} data={data:02X}");
                }
                HookAction::Return(Return::Near)
            }
            0x2100 => {
                let v = self.addr.wrapping_mul(37) ^ 0x5A; // fake chip contents
                self.ops.push(format!("R({:02X})={v:02X}", m.cpu.al()));
                if m.trace {
                    println!("        [native] LPT_READ  cmd={:02X} -> {v:02X}", m.cpu.al());
                }
                m.cpu.set_al(v);
                HookAction::Return(Return::Near)
            }
            _ => HookAction::Execute,
        }
    }
    fn interrupt(&mut self, m: &mut M, v: u8) -> IntAction {
        println!("        INT {v:02X}h (AX={:04X}) -> treated as no-op", m.cpu.ax());
        IntAction::Handled
    }
}

fn parse_addr(s: &str) -> (u16, u16) {
    let (a, b) = s.split_once(':').expect("address must be SEG:OFF in hex");
    (u16::from_str_radix(a, 16).unwrap(), u16::from_str_radix(b, 16).unwrap())
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut trace = 60u64;
    let mut max = 10_000_000u64;
    let mut near = false;
    let mut pos = Vec::new();
    let mut it = args.iter();
    while let Some(a) = it.next() {
        match a.as_str() {
            "--trace" => trace = it.next().unwrap().parse().unwrap(),
            "--max" => max = it.next().unwrap().parse().unwrap(),
            "--near" => near = true,
            _ => pos.push(a.clone()),
        }
    }
    let mut m: M = Machine::new(CpuModel::I80286, FlatMemory::new(), LogIo::default());
    m.cpu.set_ss(0x9000);
    m.cpu.set_sp(0xFFFE);
    let emp30 = pos.is_empty();
    let (seg, off) = if emp30 {
        let dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/emp30");
        let t3 = std::fs::read(dir.join("t3_2.bin")).expect("EMP-30 fixtures missing; pass a blob instead");
        let t5 = std::fs::read(dir.join("t5_0.bin")).unwrap();
        println!("EMP-30 27C256 read routine (EMP30LIB.DAT T3[2]) at 2000:6100, T5[0] at 2000:4100");
        m.write_bytes(0x2000, 0x6100, &t3);
        m.write_bytes(0x2000, 0x4100, &t5);
        m.add_hook(0x2000, 0x1100);
        m.add_hook(0x2000, 0x2100);
        (0x2000, 0x6100)
    } else {
        let data = std::fs::read(&pos[0]).expect("read blob");
        let (s, o) = parse_addr(pos.get(1).map(String::as_str).unwrap_or("2000:0000"));
        m.write_bytes(s, o, &data);
        (s, o)
    };
    m.cpu.set_ds(seg);
    m.cpu.set_es(seg);
    m.trace = trace > 0;
    let mut t = Tracer {
        left: trace,
        emp30,
        addr: 0,
        ops: Vec::new(),
    };
    let stop = if near {
        m.call_near(&mut t, seg, off, max)
    } else {
        m.call_far(&mut t, seg, off, max)
    };
    println!(
        "\nstop: {stop}  instructions: {}  approx 8086 cycles: {}",
        m.instructions, m.cycles
    );
    if emp30 {
        println!(
            "register ops: {} (first 12: {})",
            t.ops.len(),
            t.ops[..12.min(t.ops.len())].join(" ")
        );
        let mut buf = [0u8; 16];
        m.read_bytes(0x2000, 0x0130, &mut buf);
        println!("buffer ES:0130: {buf:02X?} ...");
    }
    if stop != Stop::Returned {
        std::process::exit(1);
    }
}
