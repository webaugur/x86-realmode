//! Integration test with real code from the Needham's EMP-30 programmer software.
//!
//! Fixtures (see `tools/extract_emp30_fixtures.py`):
//! * `t3_2.bin`  – EMP30LIB.DAT table 3 entry 2: the 27C256 "read 256 bytes" loop. The EXE loads
//!   it at ALG:6100 and calls it FAR. It calls LPT_WRITE (ALG:1100), LPT_READ (ALG:2100) and the
//!   address-counter helper T5 (ALG:4100), and contains a stray `INT 3` at ALG:6106.
//! * `t5_0.bin`  – table 5 entry 0: increments the 32-bit address counter at DS:08A9 and writes
//!   its low byte to programmer register 0x52.
//! * `lpt_write.bin`, `lpt_read.bin` – the EXE's own LPT_WRITE/LPT_READ link routines
//!   (load image 0000:2007 and 0000:203B), which the EXE copies to ALG:1100/ALG:2100.
//!
//! Two runs must produce the same programmer register traffic and buffer contents:
//! 1. LPT_WRITE/LPT_READ replaced by native Rust hooks (what a Pi port does);
//! 2. the original x86 link routines emulated, talking to a mock FPGA through the IoBus at
//!    0x378/0x379 (exercises port I/O, the self-modified port base and the busy-wait hook).
//!
//! The tests are skipped (pass with a note) if the fixtures are absent, e.g. in a published crate.

use std::path::Path;
use x86_realmode::{BusyWait, CpuModel, FlatMemory, HookAction, Hooks, IntAction, IoBus, Machine, Return, Stop};

const ALG: u16 = 0x2000;
const LPT: u16 = 0x378;
const BUF: u16 = 0x0130;

fn fixture(name: &str) -> Option<Vec<u8>> {
    std::fs::read(
        Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("tests/fixtures/emp30")
            .join(name),
    )
    .ok()
}

/// The "chip" being read: byte at address A.
fn rom(addr: u8) -> u8 {
    addr.wrapping_mul(37) ^ 0x5A
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Op {
    W(u8, u8),
    R(u8, u8),
}

/// Programmer model shared by both runs: register 0x52 latches the address low byte; a read of
/// raw command 0x80 returns ROM[address].
#[derive(Default)]
struct Programmer {
    addr: u8,
    log: Vec<Op>,
}
impl Programmer {
    fn write(&mut self, reg: u8, data: u8) {
        if reg == 0x52 {
            self.addr = data;
        }
        self.log.push(Op::W(reg, data));
    }
    fn read(&mut self, raw: u8) -> u8 {
        let v = if raw == 0x80 { rom(self.addr) } else { 0 };
        self.log.push(Op::R(raw, v));
        v
    }
}

fn setup<I: IoBus>(io: I) -> Option<Machine<FlatMemory, I>> {
    let t3 = fixture("t3_2.bin")?;
    let t5 = fixture("t5_0.bin")?;
    let mut m = Machine::new(CpuModel::I80286, FlatMemory::new(), io);
    m.write_bytes(ALG, 0x6100, &t3);
    m.write_bytes(ALG, 0x4100, &t5);
    m.cpu.set_ds(ALG);
    m.cpu.set_es(ALG);
    m.cpu.set_ss(0x3000);
    m.cpu.set_sp(0xFFFE);
    m.write32(ALG, 0x08A9, 0); // address counter starts at 0
    Some(m)
}

fn expected_log() -> Vec<Op> {
    let mut v = Vec::new();
    for i in 0..256u32 {
        v.push(Op::W(0x59, 0x00));
        v.push(Op::R(0x80, rom(i as u8)));
        v.push(Op::W(0x59, 0x01));
        v.push(Op::W(0x52, (i + 1) as u8));
    }
    v
}

// ---------------- run 1: native LPT_WRITE / LPT_READ ----------------

struct NativeLink {
    prog: Programmer,
    int3: u32,
}
impl<I: IoBus> Hooks<FlatMemory, I> for NativeLink {
    fn trap(&mut self, m: &mut Machine<FlatMemory, I>, _cs: u16, ip: u16) -> HookAction {
        match ip {
            0x1100 => {
                let (reg, data) = (m.cpu.al(), m.cpu.ah());
                self.prog.write(reg, data);
                // the original returns with AL/AH shuffled; fragments don't rely on it
                HookAction::Return(Return::Near)
            }
            0x2100 => {
                let v = self.prog.read(m.cpu.al());
                m.cpu.set_al(v);
                HookAction::Return(Return::Near)
            }
            _ => HookAction::Execute,
        }
    }
    fn interrupt(&mut self, _m: &mut Machine<FlatMemory, I>, v: u8) -> IntAction {
        if v == 3 {
            self.int3 += 1;
            IntAction::Handled // DOS points INT 3 at an IRET
        } else {
            IntAction::Chain
        }
    }
}

#[test]
fn emp30_27c256_read_native_hooks() {
    let Some(mut m) = setup(x86_realmode::NullIo) else {
        eprintln!("EMP-30 fixtures missing; skipped");
        return;
    };
    m.add_hook(ALG, 0x1100);
    m.add_hook(ALG, 0x2100);
    let mut h = NativeLink {
        prog: Programmer::default(),
        int3: 0,
    };
    let stop = m.call_far(&mut h, ALG, 0x6100, 1_000_000);
    assert_eq!(stop, Stop::Returned);
    assert_eq!(h.int3, 1);
    assert_eq!(h.prog.log, expected_log());
    let mut buf = [0u8; 256];
    m.read_bytes(ALG, BUF, &mut buf);
    for (i, b) in buf.iter().enumerate() {
        assert_eq!(*b, rom(i as u8), "buffer byte {i}");
    }
    assert_eq!(m.read32(ALG, 0x08A9), 256);
    assert_eq!(m.cpu.di(), BUF + 256);
    assert_eq!((m.cpu.ss(), m.cpu.sp()), (0x3000, 0xFFFE));
    println!(
        "native hooks: {} instructions, {} register ops",
        m.instructions,
        h.prog.log.len()
    );
}

// ---------------- run 2: original x86 link routines + mock FPGA on the LPT port ----------------

/// FPGA side of the EMP-30 parallel link (see the EMP-30 notes §3): a byte with D7=1 carries
/// `reg<<1 | data.0` (or a read command), the following D7=0 byte carries `data>>1`; read data
/// comes back as two nibbles on status bits 7..4 (high nibble while D7=1, low nibble after).
#[derive(Default)]
struct MockFpga {
    prog: Programmer,
    data: u8,
    first: Option<u8>,
    read_val: u8,
    status: u8,
    raw: Vec<(bool, u16, u8)>,
}
impl IoBus for MockFpga {
    fn out8(&mut self, port: u16, v: u8) {
        self.raw.push((true, port, v));
        if port != LPT {
            return;
        }
        self.data = v;
        if v & 0x80 != 0 {
            if v >> 1 < 0x50 {
                // read command (registers 0x40-0x4F)
                self.read_val = self.prog.read(v);
                self.status = (self.read_val & 0xF0) | 0x08;
                self.first = None;
            } else {
                self.first = Some(v);
            }
        } else if let Some(b1) = self.first.take() {
            self.prog.write(b1 >> 1, (v << 1) | (b1 & 1));
        } else {
            self.status = (self.read_val << 4) | 0x08;
        }
    }
    fn in8(&mut self, port: u16) -> u8 {
        let v = if port == LPT + 1 { self.status | 0x08 } else { 0xFF };
        self.raw.push((false, port, v));
        v
    }
}

struct EmulatedLink {
    int3: u32,
    busy: u32,
}
impl Hooks<FlatMemory, MockFpga> for EmulatedLink {
    fn interrupt(&mut self, _m: &mut Machine<FlatMemory, MockFpga>, v: u8) -> IntAction {
        if v == 3 {
            self.int3 += 1;
            IntAction::Handled
        } else {
            IntAction::Chain
        }
    }
    fn busy_wait(&mut self, _m: &mut Machine<FlatMemory, MockFpga>, _cs: u16, _ip: u16, n: u32) -> BusyWait {
        assert_eq!(n, 0x0C, "EMP-30 default port timing is mov cx,0Ch / loop $");
        self.busy += 1;
        BusyWait::Skip
    }
}

/// Install the EXE's link routines the way EMP30.EXE does at start-up: patch the port base into
/// the `mov dx,imm16` instructions and NOP out the doubled OUTs (routine 0000:1FCC), then copy.
fn install_link(m: &mut Machine<FlatMemory, MockFpga>) -> bool {
    let (Some(mut w), Some(mut r)) = (fixture("lpt_write.bin"), fixture("lpt_read.bin")) else {
        return false;
    };
    // `mov dx, imm16` (BA lo hi) whose immediate the EXE patches with the port base
    assert_eq!(w[0x200D - 0x2007], 0xBA);
    assert_eq!(r[0x2041 - 0x203B], 0xBA);
    w[0x200E - 0x2007..0x2010 - 0x2007].copy_from_slice(&LPT.to_le_bytes());
    r[0x2042 - 0x203B..0x2044 - 0x203B].copy_from_slice(&LPT.to_le_bytes());
    for a in [0x2015usize, 0x2022, 0x2028] {
        assert_eq!(w[a - 0x2007], 0xEE);
        w[a - 0x2007] = 0x90;
    }
    for a in [0x2045usize, 0x2057, 0x2071, 0x2081, 0x208F] {
        assert_eq!(r[a - 0x203B], 0xEE);
        r[a - 0x203B] = 0x90;
    }
    m.write_bytes(ALG, 0x1100, &w);
    m.write_bytes(ALG, 0x2100, &r);
    true
}

#[test]
fn emp30_27c256_read_emulated_link() {
    let Some(mut m) = setup(MockFpga::default()) else {
        eprintln!("EMP-30 fixtures missing; skipped");
        return;
    };
    assert!(install_link(&mut m));
    let mut h = EmulatedLink { int3: 0, busy: 0 };
    let stop = m.call_far(&mut h, ALG, 0x6100, 1_000_000);
    assert_eq!(stop, Stop::Returned);
    assert_eq!(h.int3, 1);
    assert_eq!(m.io.prog.log, expected_log());
    let mut buf = [0u8; 256];
    m.read_bytes(ALG, BUF, &mut buf);
    for (i, b) in buf.iter().enumerate() {
        assert_eq!(*b, rom(i as u8));
    }
    // per byte: 3 LPT_WRITEs with 2 timing loops each ("Out delay 1/2") and one fast LPT_READ
    // with 3 ("In delay 1/2/3")
    assert_eq!(h.busy, 256 * (3 * 2 + 3));
    // byte-level traffic of the first iteration
    let first: Vec<(bool, u16, u8)> = m.io.raw[..8].to_vec();
    assert_eq!(
        first,
        vec![
            (true, 0x378, 0xB2), // W(59,00): (0x59<<1)|0, D7=1
            (true, 0x378, 0x00), //           data>>1,     D7=0
            (true, 0x378, 0x80), // R(80): command
            (false, 0x379, (rom(0) & 0xF0) | 0x08),
            (true, 0x378, 0x00),
            (false, 0x379, (rom(0) << 4) | 0x08),
            (true, 0x378, 0xB3), // W(59,01)
            (true, 0x378, 0x00),
        ]
    );
    let outs = m.io.raw.iter().filter(|r| r.0).count();
    let ins = m.io.raw.iter().filter(|r| !r.0).count();
    assert_eq!((outs, ins), (256 * 8, 256 * 2));
    println!(
        "emulated link: {} instructions, ~{} 8086 cycles, {} OUTs, {} INs, {} busy-waits skipped",
        m.instructions, m.cycles, outs, ins, h.busy
    );
}
