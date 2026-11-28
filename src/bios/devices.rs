//! Minimal PC motherboard devices and an I/O bus with a device registration point.
//!
//! These are *cheap, correct-enough* models: just enough for a BIOS POST to find the chips and
//! for simple programs to poll them. Each has a clear TODO list in its docs. Wire them up with
//! [`PcBus`] and hand that to [`crate::Machine::new`] as the I/O bus:
//!
//! ```
//! use x86_realmode::bios::PcBus;
//! use x86_realmode::{CpuModel, FlatMemory, IoBus, Machine, NullIo};
//! let mut bus = PcBus::new(NullIo);
//! bus.out8(0x21, 0xFF);               // PIC: mask all
//! assert_eq!(bus.in8(0x21), 0xFF);
//! let mut m = Machine::new(CpuModel::I8086, FlatMemory::new(), bus);
//! # let _ = &mut m;
//! ```

use crate::io::IoBus;
use alloc::boxed::Box;
use alloc::collections::VecDeque;
use alloc::vec::Vec;

/// A device on the I/O bus. Register one with [`PcBus::register`].
pub trait PortDevice {
    /// Read a byte from `port` (an absolute port number inside the registered range).
    fn read(&mut self, port: u16) -> u8;
    /// Write a byte to `port`.
    fn write(&mut self, port: u16, val: u8);
}

/// Intel 8259A programmable interrupt controller (single, ports `20h`/`21h` or `A0h`/`A1h`).
///
/// Models ICW1-4 (vector base), the mask register, IRR/ISR reads through OCW3, and EOI
/// (non-specific and specific). Priority rotation and special mask mode are not modelled.
#[derive(Clone, Debug)]
pub struct Pic8259 {
    /// Interrupt mask register.
    pub imr: u8,
    /// Interrupt request register (set with [`Pic8259::raise`]).
    pub irr: u8,
    /// In-service register.
    pub isr: u8,
    /// Vector base programmed by ICW2.
    pub base: u8,
    icw_step: u8,
    icw1: u8,
    read_isr: bool,
}

impl Default for Pic8259 {
    fn default() -> Self {
        Pic8259 {
            imr: 0xFF,
            irr: 0,
            isr: 0,
            base: 0x08,
            icw_step: 0,
            icw1: 0,
            read_isr: false,
        }
    }
}

impl Pic8259 {
    /// Assert IRQ line `n` (0-7).
    pub fn raise(&mut self, n: u8) {
        self.irr |= 1 << (n & 7);
    }
    /// Highest-priority pending, unmasked IRQ that is not blocked by one in service: moves it
    /// from IRR to ISR and returns its interrupt vector. Feed the result to
    /// [`crate::Machine::raise_irq`].
    pub fn poll(&mut self) -> Option<u8> {
        let pending = self.irr & !self.imr;
        for n in 0..8 {
            if self.isr & (1 << n) != 0 {
                return None;
            }
            if pending & (1 << n) != 0 {
                self.irr &= !(1 << n);
                self.isr |= 1 << n;
                return Some(self.base + n);
            }
        }
        None
    }
    fn read(&mut self, a0: bool) -> u8 {
        if a0 {
            self.imr
        } else if self.read_isr {
            self.isr
        } else {
            self.irr
        }
    }
    fn write(&mut self, a0: bool, v: u8) {
        if !a0 {
            if v & 0x10 != 0 {
                self.icw1 = v;
                self.icw_step = 1;
                self.imr = 0;
                self.isr = 0;
                self.irr = 0;
            } else if v & 0x08 != 0 {
                if v & 2 != 0 {
                    self.read_isr = v & 1 != 0;
                }
            } else {
                // OCW2
                match v >> 5 {
                    1 => {
                        // non-specific EOI: clear the highest-priority (lowest-numbered) ISR bit
                        if self.isr != 0 {
                            self.isr &= !(1 << self.isr.trailing_zeros());
                        }
                    }
                    3 => self.isr &= !(1 << (v & 7)),
                    _ => {}
                }
            }
        } else {
            match self.icw_step {
                1 => {
                    self.base = v & 0xF8;
                    self.icw_step = if self.icw1 & 2 == 0 {
                        2
                    } else if self.icw1 & 1 != 0 {
                        3
                    } else {
                        0
                    };
                }
                2 => self.icw_step = if self.icw1 & 1 != 0 { 3 } else { 0 },
                3 => self.icw_step = 0,
                _ => self.imr = v,
            }
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
struct PitChannel {
    reload: u16,
    count: u16,
    mode: u8,
    access: u8, // 1 = lo, 2 = hi, 3 = lo/hi
    flip: bool,
    latched: Option<u16>,
    latch_flip: bool,
    loaded: bool,
    wrapped: bool,
    pending_lo: u8,
}

impl PitChannel {
    fn elapse(&mut self, n: u32) {
        if !self.loaded {
            return;
        }
        let period = if self.reload == 0 { 0x1_0000 } else { self.reload as u32 };
        let c = if self.count == 0 { 0x1_0000 } else { self.count as u32 };
        if n >= c {
            self.wrapped = true;
            let rem = (n - c) % period;
            self.count = (period - rem) as u16;
        } else {
            self.count = (c - n) as u16;
        }
    }
    fn out(&self) -> bool {
        if !self.loaded {
            return false;
        }
        match self.mode & 7 {
            3 | 7 => {
                let period = if self.reload == 0 {
                    0x1_0000u32
                } else {
                    self.reload as u32
                };
                (self.count as u32) > period / 2
            }
            _ => self.wrapped,
        }
    }
}

/// Intel 8253/8254 programmable interval timer (ports `40h`-`43h`).
///
/// Models mode/access programming, reload values, counter latch and read-back of a counter
/// that *decrements*: every counter read or latch also advances that counter by
/// [`Pit8253::READ_STEP`] ticks, so busy-wait and timing-test loops make progress without a
/// real-time clock. Call [`Pit8253::advance`] to feed real time (1.193182 MHz ticks).
/// TODO: gate input, modes 1/5 retrigger, BCD counting, 8254 read-back command, driving IRQ 0.
#[derive(Clone, Debug, Default)]
pub struct Pit8253 {
    ch: [PitChannel; 3],
}

impl Pit8253 {
    /// Ticks the counter moves on every software read or latch.
    pub const READ_STEP: u32 = 24;

    /// Advance all counters by `ticks` input clock cycles (1.193182 MHz).
    pub fn advance(&mut self, ticks: u32) {
        for c in &mut self.ch {
            c.elapse(ticks);
        }
    }
    /// Current OUT pin level of channel `n` (channel 2 appears on port 61h/62h bit 5).
    pub fn out(&self, n: usize) -> bool {
        self.ch[n].out()
    }
    /// Whether channel `n` has been programmed with a count (it is counting).
    pub fn is_running(&self, n: usize) -> bool {
        self.ch[n].loaded
    }
    /// Reload value programmed into channel `n` (0 means 65536).
    pub fn reload(&self, n: usize) -> u16 {
        self.ch[n].reload
    }
    fn read(&mut self, port: u16) -> u8 {
        let n = (port & 3) as usize;
        if n == 3 {
            return 0xFF;
        }
        let c = &mut self.ch[n];
        if c.latched.is_none() {
            c.elapse(Self::READ_STEP);
        }
        let v = c.latched.unwrap_or(c.count);
        match c.access {
            2 => (v >> 8) as u8,
            3 if c.latched.is_some() => {
                let b = if c.latch_flip { (v >> 8) as u8 } else { v as u8 };
                if c.latch_flip {
                    c.latched = None;
                }
                c.latch_flip = !c.latch_flip;
                b
            }
            3 => {
                let b = if c.flip { (v >> 8) as u8 } else { v as u8 };
                c.flip = !c.flip;
                b
            }
            _ => {
                c.latched = None;
                v as u8
            }
        }
    }
    fn write(&mut self, port: u16, v: u8) {
        let n = (port & 3) as usize;
        if n == 3 {
            let sc = (v >> 6) as usize;
            if sc == 3 {
                return; // read-back (8254)
            }
            let c = &mut self.ch[sc];
            let rw = (v >> 4) & 3;
            if rw == 0 {
                c.elapse(Self::READ_STEP);
                c.latched = Some(c.count);
                c.latch_flip = false;
            } else {
                c.access = rw;
                c.mode = (v >> 1) & 7;
                c.flip = false;
                c.loaded = false;
                c.wrapped = false;
                c.latched = None;
            }
            return;
        }
        let c = &mut self.ch[n];
        let load = |c: &mut PitChannel, val: u16| {
            c.reload = val;
            c.count = val;
            c.loaded = true;
            c.wrapped = false;
        };
        match c.access {
            1 => load(c, v as u16),
            2 => load(c, (v as u16) << 8),
            3 => {
                if !c.flip {
                    c.pending_lo = v;
                } else {
                    let val = (v as u16) << 8 | c.pending_lo as u16;
                    load(c, val);
                }
                c.flip = !c.flip;
            }
            _ => {}
        }
    }
}

/// Intel 8255 PPI as wired in the IBM PC/XT (ports `60h`-`63h`): keyboard scan code, system
/// control (speaker, timer gate, switch select) and the DIP-switch/status inputs.
///
/// Port 60h returns the latched keyboard scan code (0 when none; pulse port 61h bit 7 to
/// acknowledge), or the DIP switches when port 61h bit 7 is set (PC 5150 style). Port 62h
/// returns a switch nibble plus timer channel 2 OUT on bit 5 (see [`Ppi8255::xt_style`]). TODO: derive the switch banks from the equipment word and memory size exactly as
/// IBM documented (see [`PcBus::set_switches`]); cassette input; AT-style 8042 at 64h.
#[derive(Clone, Debug)]
pub struct Ppi8255 {
    /// Last byte written to port 61h.
    pub port_b: u8,
    /// Port 63h control byte.
    pub control: u8,
    /// DIP switch bank 1 (read on port 60h while port 61h bit 7 is 1).
    pub sw1: u8,
    /// DIP switch bank 2 (PC 5150 style only, see [`Ppi8255::xt_style`]).
    pub sw2: u8,
    /// `true` (default): IBM XT / clone wiring, a single DIP bank (`sw1`) read through port 62h,
    /// low nibble when port 61h bit 3 is 0, high nibble when 1. `false`: PC 5150 wiring, bank 1
    /// on port 60h (port 61h bit 7 set) and bank 2 (`sw2`) on port 62h.
    pub xt_style: bool,
    /// Scan code last queued by the keyboard.
    pub scancode: u8,
}

impl Default for Ppi8255 {
    fn default() -> Self {
        Ppi8255 {
            port_b: 0,
            control: 0,
            // IPL floppy, no FPU, 64K+ RAM bits, CGA 80x25, one drive
            sw1: 0x2D,
            sw2: 0,
            xt_style: true,
            scancode: 0,
        }
    }
}

/// MC6845 CRT controller with the CGA (`3D4`-`3DA`) or MDA (`3B4`-`3BA`) port layout. Registers
/// read back what was written; the status port toggles the horizontal/vertical retrace bits on
/// every read so retrace-wait loops terminate. TODO: real timing, light pen, snow.
#[derive(Clone, Debug)]
pub struct CrtController {
    base: u16,
    index: u8,
    /// 6845 registers R0-R17.
    pub regs: [u8; 18],
    /// Mode control register (`3x8`).
    pub mode: u8,
    /// Colour select (`3D9`).
    pub palette: u8,
    status_ctr: u32,
}

impl CrtController {
    /// New controller; `base` is `0x3D4` (CGA) or `0x3B4` (MDA).
    pub fn new(base: u16) -> Self {
        CrtController {
            base,
            index: 0,
            regs: [0; 18],
            mode: 0,
            palette: 0,
            status_ctr: 0,
        }
    }
    fn read(&mut self, port: u16) -> u8 {
        match port - self.base {
            1 | 3 => self.regs.get(self.index as usize).copied().unwrap_or(0xFF),
            4 => self.mode,
            5 => self.palette,
            6 => {
                self.status_ctr = self.status_ctr.wrapping_add(1);
                let c = self.status_ctr;
                let mut v = (c & 1) as u8; // bit 0: display disabled (retrace)
                v |= (((c >> 3) & 1) as u8) << 3; // bit 3: vertical retrace
                if self.base == 0x3B4 {
                    v |= 0xF0;
                }
                v
            }
            _ => 0xFF,
        }
    }
    fn write(&mut self, port: u16, val: u8) {
        match port - self.base {
            0 | 2 => self.index = val & 0x1F,
            1 | 3 => {
                if let Some(r) = self.regs.get_mut(self.index as usize) {
                    *r = val;
                }
            }
            4 => self.mode = val,
            5 => self.palette = val,
            _ => {}
        }
    }
}

/// Intel 8237 DMA controller (ports `00h`-`0Fh`) and the page registers (`80h`-`8Fh`). Address
/// and count registers (with the byte flip-flop), mask, mode and command are stored and read
/// back; no transfers happen (the BIOS disk services here bypass DMA). TODO: transfers if a
/// real BIOS ROM's floppy driver is ever run.
#[derive(Clone, Debug)]
pub struct Dma8237 {
    /// Channel addresses.
    pub addr: [u16; 4],
    /// Channel counts.
    pub count: [u16; 4],
    /// Page registers `80h`-`8Fh`.
    pub page: [u8; 16],
    /// Mask register (bit set = channel masked).
    pub mask: u8,
    /// Mode bytes by channel.
    pub mode: [u8; 4],
    /// Command register.
    pub command: u8,
    flip: bool,
}

impl Default for Dma8237 {
    fn default() -> Self {
        Dma8237 {
            addr: [0; 4],
            count: [0; 4],
            page: [0; 16],
            mask: 0x0F,
            mode: [0; 4],
            command: 0,
            flip: false,
        }
    }
}

impl Dma8237 {
    fn read(&mut self, port: u16) -> u8 {
        match port {
            0x80..=0x8F => self.page[(port & 0xF) as usize],
            0x00..=0x07 => {
                let ch = (port >> 1) as usize & 3;
                let v = if port & 1 == 0 { self.addr[ch] } else { self.count[ch] };
                let b = if self.flip { (v >> 8) as u8 } else { v as u8 };
                self.flip = !self.flip;
                b
            }
            0x08 => 0x01, // status: channel 0 terminal count reached (DRAM refresh), no requests
            _ => 0xFF,
        }
    }
    fn write(&mut self, port: u16, val: u8) {
        match port {
            0x80..=0x8F => self.page[(port & 0xF) as usize] = val,
            0x00..=0x07 => {
                let ch = (port >> 1) as usize & 3;
                let r = if port & 1 == 0 {
                    &mut self.addr[ch]
                } else {
                    &mut self.count[ch]
                };
                *r = if self.flip {
                    (*r & 0x00FF) | (val as u16) << 8
                } else {
                    (*r & 0xFF00) | val as u16
                };
                self.flip = !self.flip;
            }
            0x08 => self.command = val,
            0x0A => {
                let ch = val & 3;
                if val & 4 != 0 {
                    self.mask |= 1 << ch;
                } else {
                    self.mask &= !(1 << ch);
                }
            }
            0x0B => self.mode[(val & 3) as usize] = val,
            0x0C => self.flip = false,
            0x0D => {
                self.flip = false;
                self.mask = 0x0F;
            }
            0x0E => self.mask = 0,
            0x0F => self.mask = val & 0x0F,
            _ => {}
        }
    }
}

/// NEC 765 / Intel 8272 floppy disk controller (ports `3F2`, `3F4`, `3F5`, `3F7`): just enough
/// of the command interface for a BIOS POST to reset it and run its recalibrate/seek test.
///
/// Implemented: DOR reset (raises IRQ 6 and queues four SENSE INTERRUPT results), MSR
/// handshake, SPECIFY, SENSE DRIVE STATUS, RECALIBRATE, SEEK, SENSE INTERRUPT, and "drive not
/// ready" results for READ ID / READ / WRITE / FORMAT. TODO: actual sector transfers through
/// the DMA controller (the HLE BIOS reads disk images directly instead; see
/// [`super::DiskBackend`]), media change line, motor timing.
#[derive(Clone, Debug, Default)]
pub struct Fdc765 {
    /// Digital output register as last written.
    pub dor: u8,
    cmd: Vec<u8>,
    need: usize,
    result: VecDeque<u8>,
    pending_int: VecDeque<(u8, u8)>,
    pcn: [u8; 4],
    irq: bool,
}

impl Fdc765 {
    fn msr(&self) -> u8 {
        if self.dor & 4 == 0 {
            0x00
        } else if !self.result.is_empty() {
            0xD0
        } else if self.need != 0 {
            0x90
        } else {
            0x80
        }
    }
    fn take_irq(&mut self) -> bool {
        core::mem::take(&mut self.irq)
    }
    fn write_dor(&mut self, v: u8) {
        let was_running = self.dor & 4 != 0;
        self.dor = v;
        if v & 4 == 0 {
            self.cmd.clear();
            self.need = 0;
            self.result.clear();
        } else if !was_running {
            // leaving reset: IRQ 6 and one "ready changed" interrupt status per drive
            self.pending_int.clear();
            for d in 0..4u8 {
                self.pending_int.push_back((0xC0 | d, 0));
            }
            self.pcn = [0; 4];
            self.irq = true;
        }
    }
    fn write_data(&mut self, v: u8) {
        if !self.result.is_empty() {
            return;
        }
        if self.cmd.is_empty() {
            self.need = match v & 0x1F {
                0x03 => 3,
                0x04 => 2,
                0x05 | 0x06 => 9,
                0x07 => 2,
                0x08 => 1,
                0x0A => 2,
                0x0D => 6,
                0x0F => 3,
                _ => 1,
            };
        }
        self.cmd.push(v);
        if self.cmd.len() < self.need {
            return;
        }
        let c = core::mem::take(&mut self.cmd);
        self.need = 0;
        let drive = c.get(1).copied().unwrap_or(0) & 3;
        match c[0] & 0x1F {
            0x03 => {}
            0x04 => self.result.push_back(0x30 | drive),
            0x07 => {
                self.pcn[drive as usize] = 0;
                self.pending_int.push_back((0x20 | drive, 0));
                self.irq = true;
            }
            0x0F => {
                let to = c.get(2).copied().unwrap_or(0);
                self.pcn[drive as usize] = to;
                self.pending_int.push_back((0x20 | drive, to));
                self.irq = true;
            }
            0x08 => match self.pending_int.pop_front() {
                Some((st0, pcn)) => {
                    self.result.push_back(st0);
                    self.result.push_back(pcn);
                }
                None => self.result.push_back(0x80),
            },
            0x0A | 0x05 | 0x06 | 0x0D => {
                // drive not ready: abnormal termination, 7 result bytes
                self.result.extend([0x48 | drive, 0x01, 0, 0, 0, 0, 0]);
                self.irq = true;
            }
            _ => self.result.push_back(0x80),
        }
    }
    fn read(&mut self, port: u16) -> u8 {
        match port & 7 {
            2 => self.dor,
            4 => self.msr(),
            5 => self.result.pop_front().unwrap_or(0),
            7 => 0x00,
            _ => 0xFF,
        }
    }
    fn write(&mut self, port: u16, v: u8) {
        match port & 7 {
            2 => self.write_dor(v),
            5 => self.write_data(v),
            _ => {}
        }
    }
}

type Registered = (u16, u16, Box<dyn PortDevice>);

/// An [`IoBus`] with the standard PC/XT motherboard chips plus a registration point for more.
///
/// Port map: 8237 DMA `00-0F`, `80-8F`; 8259 PIC `20-21` (and a slave at `A0-A1` when enabled);
/// 8253 PIT `40-43`; 8255 PPI `60-63`; CGA `3D4-3DA`; MDA `3B4-3BA`. Anything else goes to
/// registered [`PortDevice`]s (checked **first**, so they can override the built-ins) and then
/// to the `fallback` bus (e.g. a [`crate::uart`] bus, or [`crate::NullIo`]).
pub struct PcBus<I: IoBus> {
    /// Master PIC.
    pub pic: Pic8259,
    /// Interval timer.
    pub pit: Pit8253,
    /// PC/XT PPI.
    pub ppi: Ppi8255,
    /// DMA controller.
    pub dma: Dma8237,
    /// CGA controller (ports `3D4`-`3DA`).
    pub cga: CrtController,
    /// MDA controller (ports `3B4`-`3BA`).
    pub mda: CrtController,
    kbd_reset: bool,
    timer_acc: u32,
    /// Floppy controller (ports `3F0`-`3F7`).
    pub fdc: Fdc765,
    /// Keyboard scan codes waiting to be read from port 60h.
    pub kbd: VecDeque<u8>,
    /// Bytes written to port 80h (the conventional POST diagnostic code port), oldest first,
    /// capped at 4096 entries. Port 80h is the DMA page register for channel 0 here as well.
    pub post_codes: Vec<u8>,
    /// Bus for ports no device claims.
    pub fallback: I,
    devices: Vec<Registered>,
}

impl<I: IoBus> PcBus<I> {
    /// New bus with the standard devices in their reset state.
    pub fn new(fallback: I) -> Self {
        PcBus {
            pic: Pic8259::default(),
            pit: Pit8253::default(),
            ppi: Ppi8255::default(),
            dma: Dma8237::default(),
            cga: CrtController::new(0x3D4),
            mda: CrtController::new(0x3B4),
            fdc: Fdc765::default(),
            kbd_reset: false,
            timer_acc: 0,
            kbd: VecDeque::new(),
            post_codes: Vec::new(),
            fallback,
            devices: Vec::new(),
        }
    }

    /// Register a device for ports `lo..=hi`. Registered devices win over the built-ins.
    pub fn register(&mut self, lo: u16, hi: u16, dev: Box<dyn PortDevice>) {
        self.devices.push((lo, hi, dev));
    }

    /// Set the DIP switch banks read through the PPI.
    pub fn set_switches(&mut self, sw1: u8, sw2: u8) {
        self.ppi.sw1 = sw1;
        self.ppi.sw2 = sw2;
    }

    /// Set the DIP switches from a [`crate::bios::BiosConfig`]: bank 1 becomes the low byte of
    /// the equipment word (IPL floppy, FPU, RAM bits, video, floppy count), the layout both IBM
    /// BIOSes and GLaBIOS read back through the PPI.
    pub fn configure(&mut self, cfg: &super::BiosConfig) {
        self.ppi.sw1 = cfg.equipment_word() as u8;
    }

    /// Queue a keyboard scan code. The first one is latched on port 60h and asserts IRQ 1; the
    /// next is delivered when software acknowledges by pulsing port 61h bit 7.
    pub fn push_scancode(&mut self, code: u8) {
        if self.ppi.scancode == 0 {
            self.ppi.scancode = code;
            self.pic.raise(1);
        } else {
            self.kbd.push_back(code);
        }
    }

    /// Assert IRQ 0 (call at 18.2065 Hz, or from the PIT model's channel 0).
    pub fn raise_timer_irq(&mut self) {
        self.pic.raise(0);
    }

    /// Advance the devices by `cpu_cycles` CPU clock cycles (the PIT input clock is the CPU
    /// clock / 4 on a 4.77 MHz PC) and return the next deliverable interrupt vector, if any.
    /// Channel 0 raises IRQ 0 at its programmed period once it has been programmed. Call it
    /// between short `run` slices (a few hundred instructions) with the cycles elapsed in the
    /// slice (`Machine::cycles` difference; add some when the CPU is halted) and pass the result
    /// to [`crate::Machine::raise_irq`].
    pub fn clock(&mut self, cpu_cycles: u64) -> Option<u8> {
        let ticks = (cpu_cycles / 4) as u32;
        self.pit.advance(ticks);
        if self.pit.is_running(0) {
            let period = match self.pit.reload(0) {
                0 => 65536,
                n => n as u32,
            };
            self.timer_acc += ticks;
            while self.timer_acc >= period {
                self.timer_acc -= period;
                self.pic.raise(0);
            }
        } else {
            self.timer_acc = 0;
        }
        self.poll_irq()
    }

    /// Next deliverable interrupt vector from the PIC, if any. Call between `run` slices and
    /// pass the result to [`crate::Machine::raise_irq`].
    ///
    /// This is also the devices' clock for asynchronous answers (the keyboard's `0AAh` reset
    /// response), so call it regularly, e.g. every few hundred instructions.
    pub fn poll_irq(&mut self) -> Option<u8> {
        if self.kbd_reset {
            self.kbd_reset = false;
            self.push_scancode(0xAA);
        }
        self.pic.poll()
    }
}

impl<I: IoBus> IoBus for PcBus<I> {
    fn in8(&mut self, port: u16) -> u8 {
        for (lo, hi, d) in self.devices.iter_mut() {
            if (*lo..=*hi).contains(&port) {
                return d.read(port);
            }
        }
        match port {
            0x00..=0x0F | 0x80..=0x8F => self.dma.read(port),
            0x20 | 0x21 => self.pic.read(port & 1 != 0),
            0x40..=0x43 => self.pit.read(port),
            0x60 => {
                if self.ppi.port_b & 0x80 != 0 && !self.ppi.xt_style {
                    self.ppi.sw1
                } else {
                    self.ppi.scancode
                }
            }
            0x61 => self.ppi.port_b,
            0x62 => {
                let bank = if self.ppi.xt_style { self.ppi.sw1 } else { self.ppi.sw2 };
                let sw = if self.ppi.port_b & 0x08 != 0 {
                    bank >> 4
                } else {
                    bank & 0x0F
                };
                sw & 0x0F | (self.pit.out(2) as u8) << 5
            }
            0x63 => self.ppi.control,
            0x3B4..=0x3BA => self.mda.read(port),
            0x3D4..=0x3DA => self.cga.read(port),
            0x3F0..=0x3F7 => self.fdc.read(port),
            _ => self.fallback.in8(port),
        }
    }
    fn out8(&mut self, port: u16, val: u8) {
        for (lo, hi, d) in self.devices.iter_mut() {
            if (*lo..=*hi).contains(&port) {
                return d.write(port, val);
            }
        }
        match port {
            0x00..=0x0F | 0x80..=0x8F => {
                if port == 0x80 && self.post_codes.len() < 4096 {
                    self.post_codes.push(val);
                }
                self.dma.write(port, val)
            }
            0x20 | 0x21 => self.pic.write(port & 1 != 0, val),
            0x40..=0x43 => self.pit.write(port, val),
            0x61 => {
                let old = self.ppi.port_b;
                self.ppi.port_b = val;
                // Keyboard clock released (bit 6 low -> high): the XT keyboard resets itself
                // and answers with the 0AAh basic-assurance code.
                // The answer arrives a little later (after the acknowledge in the same write),
                // so it is delivered from `poll_irq`.
                if old & 0x40 == 0 && val & 0x40 != 0 {
                    self.kbd.clear();
                    self.kbd_reset = true;
                }
                // Bit 7 rising edge acknowledges the scan code; the next queued one (if any)
                // is latched.
                if old & 0x80 == 0 && val & 0x80 != 0 {
                    self.ppi.scancode = 0;
                    if let Some(next) = self.kbd.pop_front() {
                        self.push_scancode(next);
                    }
                }
            }
            0x63 => self.ppi.control = val,
            0x3B4..=0x3BA => self.mda.write(port, val),
            0x3D4..=0x3DA => self.cga.write(port, val),
            0x3F0..=0x3F7 => {
                self.fdc.write(port, val);
                if self.fdc.take_irq() {
                    self.pic.raise(6);
                }
            }
            _ => self.fallback.out8(port, val),
        }
    }
}
