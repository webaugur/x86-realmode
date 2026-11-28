//! An optional, minimal **BIOS** for the emulated PC: a high-level-emulated (HLE) BIOS written in
//! Rust, plus the plumbing to boot a real BIOS ROM image instead. Enable with the `bios` feature.
//!
//! # HLE mode
//!
//! [`Bios::install`] does what a POST would leave behind:
//!
//! * all 256 interrupt vectors point at small stubs in segment `F000` (16 bytes each, from
//!   [`layout::STUB_BASE`]); every stub is plain `IRET` code (IRQ stubs also send the PIC EOI),
//!   and Rust services it through [`Machine::add_hook`] traps;
//! * the BIOS Data Area at `0040:0000` is filled in (COM/LPT base addresses, equipment word,
//!   memory size, keyboard buffer pointers, video state, tick counter, …);
//! * `F000:FFF0` holds a reset vector that jumps to a `HLT` loop, the model ID is at
//!   `F000:FFFE` and the BIOS date at `F000:FFF5`.
//!
//! Because services run behind real vectors, programs that hook an interrupt and chain to the
//! old handler (`pushf` / `call far`, or `jmp far`) keep working, and an option ROM may replace
//! INT 13h or INT 19h.
//!
//! [`Bios<H>`] implements [`Hooks`]; run the machine with it, or delegate to
//! [`Bios::handle_trap`] from your own hooks. The host side ([`BiosHost`]) provides the console,
//! keys, clock, printer, serial and disks.
//!
//! ```
//! use x86_realmode::bios::{Bios, BiosConfig, BasicHost};
//! use x86_realmode::{loader, CpuModel, FlatMemory, Machine, NullIo, Stop};
//!
//! let mut m = Machine::new(CpuModel::I8086, FlatMemory::new(), NullIo);
//! let mut bios = Bios::new(BasicHost::new(), BiosConfig::default());
//! bios.init(&mut m);
//! // mov ah,0Eh ; mov al,'A' ; int 10h ; int 20h
//! let com = [0xB4, 0x0E, 0xB0, b'A', 0xCD, 0x10, 0xCD, 0x20];
//! loader::load_com(&mut m, &com, 0x0800, b"").unwrap();
//! assert_eq!(m.run(&mut bios, 1_000), Stop::Host(x86_realmode::bios::layout::STOP_EXIT));
//! assert_eq!(bios.host.console, b"A");
//! ```
//!
//! # ROM mode
//!
//! [`load_rom`] places a BIOS image at the top of the 1 MiB space, [`reset`] points the CPU at
//! the reset vector `F000:FFF0`, and [`PcBus`] provides the motherboard devices a POST looks for
//! (8259 PIC, 8253 PIT, 8255 PPI, 8237 DMA, CGA/MDA, keyboard) with an I/O registration point.
//! The ROM image is a **runtime file you supply**; nothing here includes one. In particular
//! [GLaBIOS](https://github.com/640-KB/GLaBIOS) is GPLv3, so it is not bundled, vendored or
//! downloaded by this crate: keeping it an external file keeps its license from reaching this
//! crate's MIT/Apache-2.0 code. See `examples/rom_boot.rs` and the README for status.
//!
//! # Option ROMs and booting
//!
//! [`scan_option_roms`] implements the standard `C8000`-`F4000` scan (2 KB steps, `55 AA`
//! signature, length in 512-byte units, checksum, far call to `seg:0003`) for HLE mode, and
//! [`load_option_rom`] places an option ROM image where a real BIOS ROM's own scan will find
//! it. INT 19h loads the boot sector from drive `00h` (then `80h`) to `0000:7C00` through the
//! INT 13h [`DiskBackend`]; if an option ROM hooked INT 19h, [`Bios::boot_hle`] calls through
//! the IVT so the hooked handler runs instead.

pub mod devices;
mod disk;
mod host;
pub mod layout;
mod rom;
mod services;
mod video;

pub use devices::{Dma8237, Fdc765, PcBus, Pic8259, Pit8253, PortDevice, Ppi8255};
pub use disk::{DiskBackend, DiskError, Geometry, ImageDisk, SECTOR};
pub use host::{BasicHost, BiosHost, RtcTime};
pub use rom::{
    load_option_rom, load_rom, protect_rom_flat, reset, scan_option_roms, BootMode, OptionRomReport, RomError, RomInfo,
    OPTION_ROM_END, OPTION_ROM_START,
};

use crate::cpu::CpuModel;
use crate::io::IoBus;
use crate::machine::{BusyWait, HookAction, Hooks, IntAction, Machine, Stop};
use crate::memory::Memory;
use alloc::vec::Vec;
use layout::*;

/// What to do when an interrupt has no Rust service and nobody hooked its vector.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Unhandled {
    /// Return silently (`IRET`), like a BIOS stub. Default.
    Iret,
    /// Stop `run` with [`Stop::Host`]`(STOP_UNHANDLED | vector)`; resuming returns from the
    /// interrupt. Useful while porting, to find which services a program needs.
    Stop,
}

/// Machine description used by [`Bios::install`].
#[derive(Clone, Debug)]
pub struct BiosConfig {
    /// COM1..COM4 base ports (0 = absent).
    pub com: [u16; 4],
    /// LPT1..LPT3 base ports (0 = absent).
    pub lpt: [u16; 3],
    /// Conventional memory in KB (INT 12h; max 640).
    pub mem_kb: u16,
    /// Extended memory in KB (INT 15h AH=88h; 0 on PC/XT).
    pub ext_kb: u16,
    /// Number of floppy drives (0-4).
    pub floppies: u8,
    /// Number of hard disks.
    pub hard_disks: u8,
    /// Colour (80x25 CGA at `B800`) or monochrome (`B000`) display.
    pub mono: bool,
    /// Math coprocessor present (equipment bit 1).
    pub fpu: bool,
    /// Model ID byte at `F000:FFFE`: `0xFF` PC, `0xFE` XT (default), `0xFC` AT.
    pub model_id: u8,
    /// Release date string `MM/DD/YY` at `F000:FFF5`.
    pub date: [u8; 8],
    /// Offer AT-class INT 15h functions (AH=86h wait, 4Fh). Default: `true` when `model_id` is
    /// `0xFC`.
    pub at_services: bool,
    /// Policy for interrupts without a service.
    pub unhandled: Unhandled,
    /// Boot order tried by INT 19h (INT 13h drive numbers). Default `[0x00, 0x80]`.
    pub boot_order: [u8; 2],
    /// Return address used by [`Machine::call_far`] once installed (`None` = leave the machine's
    /// current `far_sentinel`). The default `F000:F008` does not collide with the reset vector
    /// at `F000:FFF0`.
    pub far_sentinel: Option<(u16, u16)>,
    /// Instruction budget for each option ROM init call and other nested calls.
    pub nested_budget: u64,
}

impl Default for BiosConfig {
    fn default() -> Self {
        BiosConfig {
            com: [0x3F8, 0x2F8, 0, 0],
            lpt: [0x378, 0, 0],
            mem_kb: 640,
            ext_kb: 0,
            floppies: 1,
            hard_disks: 0,
            mono: false,
            fpu: false,
            model_id: 0xFE,
            date: *b"01/01/92",
            at_services: false,
            unhandled: Unhandled::Iret,
            boot_order: [0x00, 0x80],
            far_sentinel: Some((0xF000, SENTINEL_ADDR)),
            nested_budget: 5_000_000,
        }
    }
}

impl BiosConfig {
    /// The equipment list word (INT 11h / `0040:0010`) this configuration describes.
    pub fn equipment_word(&self) -> u16 {
        let mut w = 0u16;
        if self.floppies > 0 {
            w |= 1 | ((self.floppies.min(4) as u16 - 1) << 6);
        }
        if self.fpu {
            w |= 2;
        }
        w |= if self.mono { 0x30 } else { 0x20 };
        let ncom = self.com.iter().filter(|p| **p != 0).count() as u16;
        let nlpt = self.lpt.iter().filter(|p| **p != 0).count() as u16;
        w |= ncom << 9;
        w |= nlpt << 14;
        w
    }
}

/// The BIOS: configuration plus the host and the bookkeeping the services need.
pub struct Bios<H: BiosHost> {
    /// Host callbacks (console, keys, disks, …). Public so the front end can reach its state.
    pub host: H,
    /// Configuration (change before [`Bios::init`]; `unhandled` can change at any time).
    pub cfg: BiosConfig,
    /// Reports of the option ROMs found by the last [`Bios::boot_hle`] scan.
    pub option_roms: Vec<OptionRomReport>,
}

impl<H: BiosHost> Bios<H> {
    /// Create a BIOS around `host`. Nothing touches the machine until [`Bios::init`].
    pub fn new(host: H, cfg: BiosConfig) -> Self {
        Bios {
            host,
            cfg,
            option_roms: Vec::new(),
        }
    }

    /// POST-equivalent setup: [`Bios::install`] plus seeding the tick counter from the host
    /// clock and a usable stack (`0030:0100`, as in IBM BIOSes).
    pub fn init<M: Memory, I: IoBus>(&mut self, m: &mut Machine<M, I>) {
        Self::install(m, &self.cfg);
        let t = self.host.ticks_now();
        m.write32(BDA_SEG, bda::TICKS, t);
        m.cpu.set_ss(0x0030);
        m.cpu.set_sp(0x0100);
    }

    /// Write the stub ROM area, the interrupt vector table and the BIOS data area, register the
    /// service traps, and set `call_far`'s sentinel. Does not need a [`Bios`] instance; services
    /// run when the machine is driven with a [`Bios`] as its [`Hooks`].
    pub fn install<M: Memory, I: IoBus>(m: &mut Machine<M, I>, cfg: &BiosConfig) {
        // --- F000 stub area ---
        for v in 0..=255u8 {
            let off = stub_offset(v);
            let code: &[u8] = match v {
                // INT 1Ch (user timer tick); push ax; mov al,20h; out 20h,al; pop ax; iret
                0x08 => &[0xCD, 0x1C, 0x50, 0xB0, 0x20, 0xE6, 0x20, 0x58, 0xCF],
                0x09..=0x0F => &[0x50, 0xB0, 0x20, 0xE6, 0x20, 0x58, 0xCF],
                0x70..=0x77 => &[0x50, 0xB0, 0x20, 0xE6, 0xA0, 0xE6, 0x20, 0x58, 0xCF],
                _ => &[0xCF],
            };
            m.write_bytes(0xF000, off, code);
            m.add_hook(0xF000, off);
            m.write16(0, v as u16 * 4, off);
            m.write16(0, v as u16 * 4 + 2, 0xF000);
        }
        m.write_bytes(0xF000, HALT_ADDR, &[0xF4, 0xEB, 0xFD]); // HLT ; JMP $-1
        m.write8(0xF000, SENTINEL_ADDR, 0xF4);
        // INT 1Eh points at the diskette parameter table, not code.
        m.write16(0, 0x1E * 4, DPT_ADDR);
        m.write_bytes(
            0xF000,
            DPT_ADDR,
            &[0xDF, 0x02, 0x25, 0x02, 0x12, 0x1B, 0xFF, 0x6C, 0xF6, 0x0F, 0x08],
        );
        // INT 15h AH=C0h configuration table: length, model, submodel, revision, features.
        m.write_bytes(0xF000, SYSCFG_ADDR, &[8, 0, cfg.model_id, 0, 1, 0x00, 0, 0, 0, 0]);
        m.write_bytes(
            0xF000,
            RESET_VECTOR,
            &[0xEA, HALT_ADDR as u8, (HALT_ADDR >> 8) as u8, 0x00, 0xF0],
        );
        m.write_bytes(0xF000, DATE_ADDR, &cfg.date);
        m.write8(0xF000, MODEL_ADDR, cfg.model_id);
        if let Some(s) = cfg.far_sentinel {
            m.far_sentinel = s;
        }

        // --- BIOS data area ---
        for off in 0..0x100u16 {
            m.write8(BDA_SEG, off, 0);
        }
        for (i, p) in cfg.com.iter().enumerate() {
            m.write16(BDA_SEG, bda::COM + 2 * i as u16, *p);
            m.write8(BDA_SEG, bda::COM_TIMEOUT + i as u16, 1);
        }
        for (i, p) in cfg.lpt.iter().enumerate() {
            m.write16(BDA_SEG, bda::LPT + 2 * i as u16, *p);
            m.write8(BDA_SEG, bda::LPT_TIMEOUT + i as u16, 20);
        }
        m.write16(BDA_SEG, bda::EQUIP, cfg.equipment_word());
        m.write16(BDA_SEG, bda::MEM_KB, cfg.mem_kb.min(640));
        // keyboard buffer: 16 words at 0040:001E..003E, empty
        m.write16(BDA_SEG, bda::KB_START, bda::KB_BUF);
        m.write16(BDA_SEG, bda::KB_END, bda::KB_BUF + 32);
        m.write16(BDA_SEG, bda::KB_HEAD, bda::KB_BUF);
        m.write16(BDA_SEG, bda::KB_TAIL, bda::KB_BUF);
        m.write8(BDA_SEG, bda::HD_COUNT, cfg.hard_disks);
        m.write16(BDA_SEG, bda::RESET_FLAG, 0);
        video::init_state(m, cfg.mono);
    }

    /// Convenience: the physical stub address (`F000:xxxx`) a vector points to after install.
    pub fn stub_addr(vector: u8) -> (u16, u16) {
        (0xF000, stub_offset(vector))
    }

    /// Host call at 18.2065 Hz: request the timer interrupt (INT 08h). The INT 08h service
    /// increments the BDA tick counter and chains INT 1Ch. Ticks that arrive while IF=0 coalesce
    /// like a real PIC with one pending request.
    pub fn tick<M: Memory, I: IoBus>(&mut self, m: &mut Machine<M, I>) {
        m.raise_irq(0x08);
    }

    /// Inject a key into the BDA keyboard buffer (`scan` code, `ascii`) and raise IRQ 1 so a
    /// program waiting in INT 16h wakes. Returns `false` when the buffer is full.
    pub fn push_key<M: Memory, I: IoBus>(&mut self, m: &mut Machine<M, I>, scan: u8, ascii: u8) -> bool {
        let ok = services::kb_push(m, (scan as u16) << 8 | ascii as u16);
        m.raise_irq(0x09);
        ok
    }

    /// Set a keyboard shift-flag bit in the BDA (`0040:0017`), e.g. `0x03` for either shift.
    pub fn set_shift_flags<M: Memory, I: IoBus>(&mut self, m: &mut Machine<M, I>, flags: u8) {
        m.write8(BDA_SEG, bda::KB_FLAGS1, flags);
    }

    /// Run the option ROM scan (`C8000`-`F4000`) in HLE mode. See [`scan_option_roms`].
    pub fn scan_option_roms<M: Memory, I: IoBus>(&mut self, m: &mut Machine<M, I>) -> Vec<OptionRomReport> {
        let budget = self.cfg.nested_budget;
        scan_option_roms(m, self, budget)
    }

    /// HLE boot: [`Bios::init`], option ROM scan, then `INT 19h` through the IVT (so an option
    /// ROM that hooked INT 19h gets control), and run for at most `max_instructions`.
    pub fn boot_hle<M: Memory, I: IoBus>(&mut self, m: &mut Machine<M, I>, max_instructions: u64) -> Stop {
        m.power_on_reset();
        self.init(m);
        m.cpu.set_cs(0xF000);
        m.cpu.ip = HALT_ADDR;
        self.option_roms = self.scan_option_roms(m);
        m.cpu.set_ds(0);
        m.cpu.set_es(0);
        m.cpu.set_cs(0xF000);
        m.cpu.flags |= crate::cpu::flags::IF;
        match m.interrupt(self, 0x19, HALT_ADDR) {
            Ok(()) => m.run(self, max_instructions),
            Err(s) => s,
        }
    }

    /// Start a machine in `mode`: [`BootMode::Hle`] is [`Bios::boot_hle`]; [`BootMode::Rom`]
    /// resets the CPU to `F000:FFF0` and runs whatever ROM was loaded with [`load_rom`].
    pub fn start<M: Memory, I: IoBus>(&mut self, m: &mut Machine<M, I>, mode: BootMode, max_instructions: u64) -> Stop {
        match mode {
            BootMode::Hle => self.boot_hle(m, max_instructions),
            BootMode::Rom => {
                reset(m);
                m.run(self, max_instructions)
            }
        }
    }

    /// Service one stub trap. Call this from your own [`Hooks::trap`] if you wrap [`Bios`]; it
    /// returns [`HookAction::Execute`] for addresses that are not BIOS stubs.
    pub fn handle_trap<M: Memory, I: IoBus>(&mut self, m: &mut Machine<M, I>, cs: u16, ip: u16) -> HookAction {
        if cs != 0xF000 {
            return HookAction::Execute;
        }
        match stub_vector(ip) {
            Some(v) => self.service(m, v),
            None => HookAction::Execute,
        }
    }

    fn service<M: Memory, I: IoBus>(&mut self, m: &mut Machine<M, I>, v: u8) -> HookAction {
        use crate::machine::Return::IretKeepFlags;
        use HookAction::Return;
        match v {
            0x08 => {
                services::timer_tick(m);
                HookAction::Execute
            }
            0x09 => {
                services::keyboard_irq(self, m);
                HookAction::Execute
            }
            0x10 => {
                video::int10(self, m);
                Return(IretKeepFlags)
            }
            0x11 => {
                let w = m.read16(BDA_SEG, bda::EQUIP);
                m.cpu.set_ax(w);
                Return(IretKeepFlags)
            }
            0x12 => {
                let w = m.read16(BDA_SEG, bda::MEM_KB);
                m.cpu.set_ax(w);
                Return(IretKeepFlags)
            }
            0x13 => {
                services::int13(self, m);
                Return(IretKeepFlags)
            }
            0x14 => {
                services::int14(self, m);
                Return(IretKeepFlags)
            }
            0x15 => {
                services::int15(self, m);
                Return(IretKeepFlags)
            }
            0x16 => services::int16(self, m),
            0x17 => {
                services::int17(self, m);
                Return(IretKeepFlags)
            }
            0x18 => HookAction::Stop(STOP_INT18),
            0x19 => services::bootstrap(self, m),
            0x1A => {
                services::int1a(self, m);
                Return(IretKeepFlags)
            }
            0x20 => HookAction::Stop(STOP_EXIT),
            // exceptions, other IRQs, user-hook vectors, DOS idle/multiplex: silent IRET
            0x00..=0x07 | 0x0A..=0x0F | 0x1B..=0x1F | 0x23 | 0x24 | 0x28..=0x2F | 0x70..=0x77 => HookAction::Execute,
            _ => match self.cfg.unhandled {
                Unhandled::Iret => HookAction::Execute,
                Unhandled::Stop => HookAction::Stop(STOP_UNHANDLED | v as u32),
            },
        }
    }
}

impl<H: BiosHost, M: Memory, I: IoBus> Hooks<M, I> for Bios<H> {
    fn interrupt(&mut self, _m: &mut Machine<M, I>, _vector: u8) -> IntAction {
        // Always dispatch through the IVT: the stub traps do the work, so user and option-ROM
        // handlers that chain to the old vector behave as on real hardware.
        IntAction::Chain
    }
    fn trap(&mut self, m: &mut Machine<M, I>, cs: u16, ip: u16) -> HookAction {
        self.handle_trap(m, cs, ip)
    }
    fn busy_wait(&mut self, _m: &mut Machine<M, I>, _cs: u16, _ip: u16, _iterations: u32) -> BusyWait {
        BusyWait::Skip
    }
}

/// CPU model matching a BIOS model ID, as a hint for examples (`0xFC` -> 286, else 8086).
pub fn cpu_model_for(model_id: u8) -> CpuModel {
    if model_id == 0xFC {
        CpuModel::I80286
    } else {
        CpuModel::I8086
    }
}
