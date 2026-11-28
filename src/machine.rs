//! The machine: CPU + memory + I/O, the execution API and the host hook mechanism.

use crate::cpu::{flags, Cpu, CpuModel};
use crate::io::IoBus;
use crate::memory::{linear, Memory};
use alloc::vec::Vec;
use core::fmt;

/// Why [`Machine::run`] (or [`Machine::step`]) returned.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stop {
    /// The instruction budget given to `run` was used up.
    InstructionLimit,
    /// Execution reached a breakpoint (before executing the instruction there). Calling
    /// `run`/`step` again continues past it.
    Breakpoint {
        /// CS at the breakpoint.
        cs: u16,
        /// IP at the breakpoint.
        ip: u16,
    },
    /// A procedure started with [`Machine::call_far`]/[`Machine::call_near`] returned to its
    /// sentinel return address.
    Returned,
    /// `HLT` executed with no interrupt pending. CS:IP points after the `HLT`.
    Halted,
    /// A host hook asked to stop with this code.
    Host(u32),
    /// An undefined opcode (8086 model) or one with no handler. CS:IP points at the instruction.
    InvalidOpcode {
        /// CS of the instruction.
        cs: u16,
        /// IP of the instruction (first prefix byte).
        ip: u16,
        /// The opcode byte (for `0F xx` the second byte, or-ed with 0x0F00).
        opcode: u16,
    },
    /// A recognised but unimplemented feature (e.g. the `67` address-size prefix).
    Unsupported {
        /// CS of the instruction.
        cs: u16,
        /// IP of the instruction.
        ip: u16,
        /// What was not supported.
        what: &'static str,
    },
    /// An interrupt whose vector in the IVT is 0000:0000 and which no hook handled
    /// (only when [`Machine::stop_on_null_vector`] is set). CS:IP points at the instruction that
    /// raised it.
    UnhandledInterrupt {
        /// Interrupt number.
        vector: u8,
        /// CS of the instruction that raised it.
        cs: u16,
        /// IP of the instruction that raised it.
        ip: u16,
    },
}

impl fmt::Display for Stop {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Stop::InstructionLimit => write!(f, "instruction limit reached"),
            Stop::Breakpoint { cs, ip } => write!(f, "breakpoint at {cs:04X}:{ip:04X}"),
            Stop::Returned => write!(f, "returned to sentinel"),
            Stop::Halted => write!(f, "HLT"),
            Stop::Host(c) => write!(f, "host stop ({c})"),
            Stop::InvalidOpcode { cs, ip, opcode } => {
                write!(f, "invalid opcode {opcode:02X} at {cs:04X}:{ip:04X}")
            }
            Stop::Unsupported { cs, ip, what } => write!(f, "unsupported {what} at {cs:04X}:{ip:04X}"),
            Stop::UnhandledInterrupt { vector, cs, ip } => {
                write!(f, "unhandled INT {vector:02X}h at {cs:04X}:{ip:04X}")
            }
        }
    }
}

impl Stop {
    pub(crate) fn rewinds_ip(&self) -> bool {
        matches!(
            self,
            Stop::InvalidOpcode { .. } | Stop::Unsupported { .. } | Stop::UnhandledInterrupt { .. }
        )
    }
}

/// What the emulator should do after [`Hooks::interrupt`] returns.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum IntAction {
    /// Not handled here: dispatch through the IVT like a real CPU.
    Chain,
    /// The host serviced it natively. Nothing is pushed; execution continues at the current
    /// CS:IP, which is the return address the CPU would have pushed (the instruction after
    /// `INT n`; see the README for faults). Set registers/flags (e.g. CF) directly.
    Handled,
    /// Stop `run` with [`Stop::Host`]. CS:IP is the return address, so `run` can resume.
    Stop(u32),
}

/// How to leave a native routine installed with [`Machine::add_hook`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Return {
    /// `RET` (pop IP).
    Near,
    /// `RET n`.
    NearPop(u16),
    /// `RETF` (pop IP, CS).
    Far,
    /// `RETF n`.
    FarPop(u16),
    /// `IRET` (pop IP, CS, FLAGS).
    Iret,
    /// `IRET` that keeps the current arithmetic flags (CF/ZF results of a BIOS-style service).
    IretKeepFlags,
}

/// What the emulator should do after [`Hooks::trap`] returns.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HookAction {
    /// Run the original x86 instruction at this address (the hook only observed it).
    Execute,
    /// The host replaced the routine; perform this return and continue.
    Return(Return),
    /// The host set CS:IP itself (e.g. a jump); continue there.
    Resume,
    /// Stop `run` with [`Stop::Host`], leaving CS:IP at the hooked address. The hook is skipped
    /// once on the next `step`, so resuming executes the original code.
    Stop(u32),
}

/// Decision for a detected busy-wait loop (`LOOP $`, bytes `E2 FE`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BusyWait {
    /// Iterate it instruction by instruction (exact, slow).
    Emulate,
    /// Finish it at once: CX = 0, cycles are still accounted (17 per iteration, 8086 timing).
    /// The hook may sleep to reproduce the real-time delay.
    Skip,
}

/// Kind of an address trap.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TrapKind {
    /// Stop with [`Stop::Breakpoint`].
    Breakpoint,
    /// Call [`Hooks::trap`].
    Hook,
}

/// Host callbacks. Every method has a default, so implement only what you need.
/// `()` implements it with all defaults.
pub trait Hooks<M: Memory, I: IoBus> {
    /// Called for every interrupt (software `INT n`, `INT3`, `INTO`, exceptions, and IRQs raised
    /// with [`Machine::raise_irq`]) before the IVT is consulted. Typical use: emulate DOS (21h),
    /// BIOS video/keyboard/serial/time (10h/16h/14h/1Ah) services natively.
    fn interrupt(&mut self, _m: &mut Machine<M, I>, _vector: u8) -> IntAction {
        IntAction::Chain
    }
    /// Called when execution reaches an address registered with [`Machine::add_hook`].
    fn trap(&mut self, _m: &mut Machine<M, I>, _cs: u16, _ip: u16) -> HookAction {
        HookAction::Execute
    }
    /// Called when a `LOOP $` busy-wait is about to run `iterations` times (CX, with 0 meaning
    /// 65536). The default skips it.
    fn busy_wait(&mut self, _m: &mut Machine<M, I>, _cs: u16, _ip: u16, _iterations: u32) -> BusyWait {
        BusyWait::Skip
    }
    /// Called before every instruction while [`Machine::trace`] is true.
    fn trace(&mut self, _m: &mut Machine<M, I>) {}
}

impl<M: Memory, I: IoBus> Hooks<M, I> for () {}

#[derive(Clone, Copy, Debug)]
struct Sentinel {
    lin: u32,
    sp: u16,
    ss: u16,
}

/// A complete real-mode machine: register file, memory, I/O bus and emulator state.
///
/// `M` and `I` are generic (monomorphised) so memory and port accesses inline; use
/// [`crate::FlatMemory`] and your own [`IoBus`].
pub struct Machine<M: Memory, I: IoBus> {
    /// Registers.
    pub cpu: Cpu,
    /// Memory.
    pub mem: M,
    /// I/O bus.
    pub io: I,
    /// Emulated CPU generation.
    pub model: CpuModel,
    /// Instructions executed (each REP string instruction and each skipped busy loop count as one).
    pub instructions: u64,
    /// Approximate 8086 clock cycles consumed (see README: base timings, not bus-exact).
    pub cycles: u64,
    /// Stop with [`Stop::UnhandledInterrupt`] instead of jumping to 0000:0000 when an IVT entry
    /// is null and no hook handled the interrupt. Default `true`.
    pub stop_on_null_vector: bool,
    /// Call [`Hooks::trace`] before every instruction.
    pub trace: bool,
    /// Return address used by [`Machine::call_far`]. Default F000:FFF0.
    pub far_sentinel: (u16, u16),
    /// Return offset used by [`Machine::call_near`]. Default 0xFFFE.
    pub near_sentinel: u16,
    /// On 80186+ models, raise INT 6 for an undefined opcode instead of stopping with
    /// [`Stop::InvalidOpcode`]. Default `false` (stopping is more useful when porting).
    pub invalid_opcode_int6: bool,
    pub(crate) busy_loop: Option<u32>,
    pub(crate) a20_mask: u32,
    pub(crate) start_ip: u16,
    pub(crate) halted: bool,
    pub(crate) inhibit_irq: bool,
    irq_pending: [u64; 4],
    any_irq: bool,
    traps: Vec<(u32, TrapKind)>,
    trap_pages: [u64; 5],
    skip_trap: Option<u32>,
    returns: Vec<Sentinel>,
}

impl<M: Memory, I: IoBus> Machine<M, I> {
    /// New machine. Registers are zero, FLAGS = 0x0002 (interrupts disabled), A20 off
    /// (addresses wrap at 1 MiB like an 8086).
    pub fn new(model: CpuModel, mem: M, io: I) -> Self {
        let mut m = Machine {
            cpu: Cpu::default(),
            mem,
            io,
            model,
            instructions: 0,
            cycles: 0,
            stop_on_null_vector: true,
            trace: false,
            far_sentinel: (0xF000, 0xFFF0),
            near_sentinel: 0xFFFE,
            invalid_opcode_int6: false,
            busy_loop: None,
            a20_mask: 0xF_FFFF,
            start_ip: 0,
            halted: false,
            inhibit_irq: false,
            irq_pending: [0; 4],
            any_irq: false,
            traps: Vec::new(),
            trap_pages: [0; 5],
            skip_trap: None,
            returns: Vec::new(),
        };
        m.cpu.flags = m.normalize_flags(0);
        m
    }

    /// Power-on reset of the CPU state: all registers cleared, `CS:IP = F000:FFF0` (the 8086
    /// reset vector, physical `FFFF0`), interrupts disabled, no pending IRQs, not halted, and
    /// outstanding `call_far`/`call_near` sentinels forgotten. Memory, the I/O bus, traps and
    /// options are left alone.
    pub fn power_on_reset(&mut self) {
        self.cpu = Cpu::default();
        self.cpu.flags = self.normalize_flags(0);
        self.cpu.set_cs(0xF000);
        self.cpu.ip = 0xFFF0;
        self.halted = false;
        self.inhibit_irq = false;
        self.busy_loop = None;
        self.irq_pending = [0; 4];
        self.any_irq = false;
        self.skip_trap = None;
        self.returns.clear();
    }

    /// Enable or disable the A20 line. Disabled (default): FFFF:0010 wraps to 0. Enabled: the
    /// HMA (0x100000-0x10FFEF) is addressable.
    pub fn set_a20(&mut self, enabled: bool) {
        self.a20_mask = if enabled { 0x1F_FFFF } else { 0xF_FFFF };
    }

    /// Physical address of `seg:off` after A20 masking.
    #[inline]
    pub fn lin(&self, seg: u16, off: u16) -> u32 {
        linear(seg, off) & self.a20_mask
    }

    // ---- public memory helpers (segment values, offset wraps within the segment) ----

    /// Read a byte at `seg:off`.
    #[inline]
    pub fn read8(&mut self, seg: u16, off: u16) -> u8 {
        let a = self.lin(seg, off);
        self.mem.read_u8(a)
    }
    /// Write a byte at `seg:off`.
    #[inline]
    pub fn write8(&mut self, seg: u16, off: u16, v: u8) {
        let a = self.lin(seg, off);
        self.mem.write_u8(a, v)
    }
    /// Read a word at `seg:off` (offset FFFF wraps to 0 inside the segment, as on an 8086).
    #[inline]
    pub fn read16(&mut self, seg: u16, off: u16) -> u16 {
        if off != 0xFFFF {
            let a = self.lin(seg, off);
            if a < 0x10_FFFF {
                return self.mem.read_u16(a);
            }
        }
        self.read8(seg, off) as u16 | (self.read8(seg, off.wrapping_add(1)) as u16) << 8
    }
    /// Write a word at `seg:off`.
    #[inline]
    pub fn write16(&mut self, seg: u16, off: u16, v: u16) {
        if off != 0xFFFF {
            let a = self.lin(seg, off);
            if a < 0x10_FFFF {
                return self.mem.write_u16(a, v);
            }
        }
        self.write8(seg, off, v as u8);
        self.write8(seg, off.wrapping_add(1), (v >> 8) as u8);
    }
    /// Read a dword at `seg:off`.
    #[inline]
    pub fn read32(&mut self, seg: u16, off: u16) -> u32 {
        self.read16(seg, off) as u32 | (self.read16(seg, off.wrapping_add(2)) as u32) << 16
    }
    /// Write a dword at `seg:off`.
    #[inline]
    pub fn write32(&mut self, seg: u16, off: u16, v: u32) {
        self.write16(seg, off, v as u16);
        self.write16(seg, off.wrapping_add(2), (v >> 16) as u16);
    }
    /// Copy `buf.len()` bytes from `seg:off` (offset wraps within the segment).
    pub fn read_bytes(&mut self, seg: u16, off: u16, buf: &mut [u8]) {
        for (i, b) in buf.iter_mut().enumerate() {
            *b = self.read8(seg, off.wrapping_add(i as u16));
        }
    }
    /// Copy `data` to `seg:off` (offset wraps within the segment).
    pub fn write_bytes(&mut self, seg: u16, off: u16, data: &[u8]) {
        for (i, b) in data.iter().enumerate() {
            self.write8(seg, off.wrapping_add(i as u16), *b);
        }
    }
    /// Push a word on SS:SP.
    #[inline]
    pub fn push16(&mut self, v: u16) {
        let sp = self.cpu.sp().wrapping_sub(2);
        self.cpu.set_sp(sp);
        let ss = self.cpu.ss();
        self.write16(ss, sp, v);
    }
    /// Pop a word from SS:SP.
    #[inline]
    pub fn pop16(&mut self) -> u16 {
        let sp = self.cpu.sp();
        let ss = self.cpu.ss();
        let v = self.read16(ss, sp);
        self.cpu.set_sp(sp.wrapping_add(2));
        v
    }
    /// Perform a return as if the CPU executed it (for native hooks).
    pub fn do_return(&mut self, r: Return) {
        match r {
            Return::Near => self.cpu.ip = self.pop16(),
            Return::NearPop(n) => {
                self.cpu.ip = self.pop16();
                let sp = self.cpu.sp().wrapping_add(n);
                self.cpu.set_sp(sp);
            }
            Return::Far | Return::FarPop(_) => {
                self.cpu.ip = self.pop16();
                let cs = self.pop16();
                self.cpu.set_cs(cs);
                if let Return::FarPop(n) = r {
                    let sp = self.cpu.sp().wrapping_add(n);
                    self.cpu.set_sp(sp);
                }
            }
            Return::Iret | Return::IretKeepFlags => {
                self.cpu.ip = self.pop16();
                let cs = self.pop16();
                self.cpu.set_cs(cs);
                let f = self.pop16() as u32;
                let f = if r == Return::IretKeepFlags {
                    (f & !flags::ARITH) | (self.cpu.flags & flags::ARITH)
                } else {
                    f
                };
                self.cpu.flags = (self.cpu.flags & 0xFFFF_0000) | self.normalize_flags(f) & 0xFFFF;
            }
        }
    }

    /// Apply the model's fixed FLAGS bits.
    #[inline]
    pub(crate) fn normalize_flags(&self, f: u32) -> u32 {
        match self.model {
            CpuModel::I8086 | CpuModel::I80186 => (f & 0x0FD5) | 0xF002,
            CpuModel::I80286 => (f & 0x0FD5) | 0x0002,
            CpuModel::I80386 => (f & 0x0003_7FD5) | 0x0002,
        }
    }

    // ---- traps / breakpoints ----

    /// Register a breakpoint at `seg:off` (matched by physical address).
    pub fn add_breakpoint(&mut self, seg: u16, off: u16) {
        self.add_trap(seg, off, TrapKind::Breakpoint)
    }
    /// Register a native hook at `seg:off`: when execution reaches it, [`Hooks::trap`] runs
    /// before the instruction there. Use it to replace calls into code you do not load (e.g.
    /// routines in the original EXE) with Rust.
    pub fn add_hook(&mut self, seg: u16, off: u16) {
        self.add_trap(seg, off, TrapKind::Hook)
    }
    /// Register a trap of either kind.
    pub fn add_trap(&mut self, seg: u16, off: u16, kind: TrapKind) {
        let lin = self.lin(seg, off);
        match self.traps.binary_search_by_key(&lin, |t| t.0) {
            Ok(i) => self.traps[i].1 = kind,
            Err(i) => self.traps.insert(i, (lin, kind)),
        }
        let p = (lin >> 12) as usize;
        self.trap_pages[p / 64] |= 1 << (p % 64);
    }
    /// Remove a trap.
    pub fn remove_trap(&mut self, seg: u16, off: u16) {
        let lin = self.lin(seg, off);
        if let Ok(i) = self.traps.binary_search_by_key(&lin, |t| t.0) {
            self.traps.remove(i);
        }
        self.trap_pages = [0; 5];
        for &(l, _) in &self.traps {
            let p = (l >> 12) as usize;
            self.trap_pages[p / 64] |= 1 << (p % 64);
        }
    }
    /// Remove all traps.
    pub fn clear_traps(&mut self) {
        self.traps.clear();
        self.trap_pages = [0; 5];
    }

    // ---- interrupts ----

    /// Request a hardware interrupt (e.g. 0x08 timer, 0x0C COM1). It is delivered before the next
    /// instruction once IF=1, lowest vector first.
    pub fn raise_irq(&mut self, vector: u8) {
        self.irq_pending[(vector / 64) as usize] |= 1 << (vector % 64);
        self.any_irq = true;
    }

    /// Whether the CPU is halted (waiting for an interrupt after `HLT`).
    pub fn is_halted(&self) -> bool {
        self.halted
    }

    fn take_irq(&mut self) -> Option<u8> {
        for (i, w) in self.irq_pending.iter_mut().enumerate() {
            if *w != 0 {
                let b = w.trailing_zeros();
                *w &= !(1 << b);
                let v = (i as u32 * 64 + b) as u8;
                self.any_irq = self.irq_pending.iter().any(|w| *w != 0);
                return Some(v);
            }
        }
        self.any_irq = false;
        None
    }

    /// Deliver interrupt `vector`: ask the hooks, then dispatch through the IVT.
    /// `ret_ip` is the IP that will be pushed (and that a native handler continues at).
    pub(crate) fn interrupt<H: Hooks<M, I>>(&mut self, h: &mut H, vector: u8, ret_ip: u16) -> Result<(), Stop> {
        self.cpu.ip = ret_ip;
        match h.interrupt(self, vector) {
            IntAction::Handled => return Ok(()),
            IntAction::Stop(c) => return Err(Stop::Host(c)),
            IntAction::Chain => {}
        }
        let base = vector as u16 * 4;
        let off = self.read16(0, base);
        let seg = self.read16(0, base + 2);
        if off == 0 && seg == 0 && self.stop_on_null_vector {
            return Err(Stop::UnhandledInterrupt {
                vector,
                cs: self.cpu.cs(),
                ip: self.start_ip,
            });
        }
        let f = self.cpu.flags as u16;
        self.push16(f);
        let cs = self.cpu.cs();
        self.push16(cs);
        self.push16(ret_ip);
        self.cpu.flags &= !(flags::IF | flags::TF);
        self.cpu.set_cs(seg);
        self.cpu.ip = off;
        self.cycles += 51;
        Ok(())
    }

    // ---- execution ----

    /// Execute one instruction (or deliver one pending interrupt, or run one native hook).
    pub fn step<H: Hooks<M, I>>(&mut self, h: &mut H) -> Result<(), Stop> {
        if let Some(top) = self.returns.last() {
            if self.cpu.sp() == top.sp && self.cpu.ss() == top.ss && self.lin(self.cpu.cs(), self.cpu.ip) == top.lin {
                self.returns.pop();
                return Err(Stop::Returned);
            }
        }
        if self.any_irq && !self.inhibit_irq && self.cpu.flags & flags::IF != 0 {
            if let Some(v) = self.take_irq() {
                self.halted = false;
                self.start_ip = self.cpu.ip;
                let ip = self.cpu.ip;
                return self.interrupt(h, v, ip);
            }
        }
        self.inhibit_irq = false;
        if self.halted {
            return Err(Stop::Halted);
        }
        if !self.traps.is_empty() {
            let cs = self.cpu.cs();
            let ip = self.cpu.ip;
            let lin = self.lin(cs, ip);
            if self.skip_trap.is_some() && self.skip_trap != Some(lin) {
                // the host moved on (e.g. loaded another program): forget the one-shot skip
                self.skip_trap = None;
            }
            let p = (lin >> 12) as usize;
            if self.trap_pages[p / 64] & (1 << (p % 64)) != 0 {
                if let Ok(i) = self.traps.binary_search_by_key(&lin, |t| t.0) {
                    if self.skip_trap == Some(lin) {
                        self.skip_trap = None;
                    } else {
                        match self.traps[i].1 {
                            TrapKind::Breakpoint => {
                                self.skip_trap = Some(lin);
                                return Err(Stop::Breakpoint { cs, ip });
                            }
                            TrapKind::Hook => match h.trap(self, cs, ip) {
                                HookAction::Execute => {}
                                HookAction::Return(r) => {
                                    self.do_return(r);
                                    self.instructions += 1;
                                    return Ok(());
                                }
                                HookAction::Resume => {
                                    self.instructions += 1;
                                    return Ok(());
                                }
                                HookAction::Stop(c) => {
                                    self.skip_trap = Some(lin);
                                    return Err(Stop::Host(c));
                                }
                            },
                        }
                    }
                }
            }
        }
        if self.trace {
            h.trace(self);
        }
        let tf = self.cpu.flags & flags::TF != 0;
        self.start_ip = self.cpu.ip;
        if let Err(e) = self.exec(h) {
            if e.rewinds_ip() {
                self.cpu.ip = self.start_ip;
            }
            return Err(e);
        }
        self.instructions += 1;
        if tf {
            let ip = self.cpu.ip;
            self.interrupt(h, 1, ip)?;
        }
        Ok(())
    }

    /// Run until something stops execution or `max_instructions` more instructions have run.
    pub fn run<H: Hooks<M, I>>(&mut self, h: &mut H, max_instructions: u64) -> Stop {
        let end = self.instructions.saturating_add(max_instructions);
        loop {
            if self.instructions >= end {
                return Stop::InstructionLimit;
            }
            if let Err(s) = self.step(h) {
                return s;
            }
        }
    }

    /// Call the far procedure at `cs:ip` and run it until it returns (`RETF`) to the sentinel
    /// address [`Machine::far_sentinel`]. Registers other than CS:IP:SP are whatever you set.
    /// Returns [`Stop::Returned`] on a normal return, or the first other stop reason.
    /// May be nested (a native hook can call back into x86 code).
    pub fn call_far<H: Hooks<M, I>>(&mut self, h: &mut H, cs: u16, ip: u16, max_instructions: u64) -> Stop {
        let (ss, sp) = (self.cpu.ss(), self.cpu.sp());
        let (rs, ro) = self.far_sentinel;
        self.push16(rs);
        self.push16(ro);
        self.returns.push(Sentinel {
            lin: self.lin(rs, ro),
            sp,
            ss,
        });
        self.cpu.set_cs(cs);
        self.cpu.ip = ip;
        self.run_call(h, max_instructions)
    }

    /// Call the near procedure at `cs:ip` and run it until it returns (`RET`) to offset
    /// [`Machine::near_sentinel`] in the same segment.
    pub fn call_near<H: Hooks<M, I>>(&mut self, h: &mut H, cs: u16, ip: u16, max_instructions: u64) -> Stop {
        let (ss, sp) = (self.cpu.ss(), self.cpu.sp());
        let ro = self.near_sentinel;
        self.push16(ro);
        self.returns.push(Sentinel {
            lin: self.lin(cs, ro),
            sp,
            ss,
        });
        self.cpu.set_cs(cs);
        self.cpu.ip = ip;
        self.run_call(h, max_instructions)
    }

    fn run_call<H: Hooks<M, I>>(&mut self, h: &mut H, max: u64) -> Stop {
        // On any stop other than `Returned` the sentinel stays armed, so the host can inspect
        // state and call `run` again; it still gets `Stop::Returned` when the procedure returns.
        // Use `abort_calls` to give up on outstanding calls.
        self.run(h, max)
    }

    /// Forget all outstanding `call_far`/`call_near` sentinels.
    pub fn abort_calls(&mut self) {
        self.returns.clear();
    }

    /// Number of outstanding `call_far`/`call_near` sentinels.
    pub fn call_depth(&self) -> usize {
        self.returns.len()
    }
}
