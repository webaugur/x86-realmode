//! ROM plumbing: loading a BIOS image, option ROMs and their scan, and CPU reset.

use super::layout::BDA_SEG;
use crate::io::IoBus;
use crate::machine::{Hooks, Machine, Stop};
use crate::memory::Memory;
use alloc::vec::Vec;
use core::fmt;

/// First option ROM segment scanned (`C800:0000` = `C8000`).
pub const OPTION_ROM_START: u16 = 0xC800;
/// Segment where the option ROM scan stops (`F400:0000` = `F4000`, exclusive).
pub const OPTION_ROM_END: u16 = 0xF400;
const SLOT_PARAGRAPHS: u16 = 0x80; // 2 KB

/// How [`crate::bios::Bios::start`] boots the machine.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum BootMode {
    /// Rust BIOS (HLE): install the IVT/BDA/stubs, scan option ROMs, run INT 19h.
    #[default]
    Hle,
    /// Reset to `F000:FFF0` and run a BIOS ROM image loaded with [`load_rom`].
    Rom,
}

/// Why a ROM could not be loaded.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RomError {
    /// BIOS image size is not a power of two between 2 KB and 128 KB.
    BadSize(usize),
    /// The image would not fit between `C0000` and the end of the 1 MiB space.
    BadBase {
        /// Requested physical base.
        base: u32,
        /// Image length.
        len: usize,
    },
    /// Missing `55 AA` signature, truncated, or length byte of zero.
    NotOptionRom,
    /// The option ROM checksum is not zero.
    BadChecksum,
    /// Segment outside the option ROM window or not 2 KB aligned.
    BadSegment(u16),
    /// No free 2 KB slot left.
    NoSpace,
}

impl fmt::Display for RomError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            RomError::BadSize(n) => write!(f, "BIOS image size {n} is not a power of two between 2 KB and 128 KB"),
            RomError::BadBase { base, len } => write!(f, "{len} bytes do not fit at physical {base:05X}"),
            RomError::NotOptionRom => write!(f, "not an option ROM (no 55 AA signature / length)"),
            RomError::BadChecksum => write!(f, "option ROM checksum is not zero"),
            RomError::BadSegment(s) => write!(f, "segment {s:04X} is outside C800-F3FF or not 2 KB aligned"),
            RomError::NoSpace => write!(f, "no free option ROM slot"),
        }
    }
}

#[cfg(feature = "std")]
impl std::error::Error for RomError {}

/// What [`load_rom`] did.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RomInfo {
    /// Physical load address.
    pub base: u32,
    /// Image length in bytes.
    pub len: usize,
    /// Byte-wise sum of the image modulo 256 (0 for a ROM with a valid checksum byte).
    pub sum: u8,
    /// `sum == 0`. Many BIOSes (GLaBIOS included) fill the last byte so this holds; it is only
    /// reported, never enforced.
    pub checksum_ok: bool,
    /// The image covers the reset vector at physical `FFFF0`.
    pub covers_reset_vector: bool,
}

fn sum(data: &[u8]) -> u8 {
    data.iter().fold(0u8, |a, b| a.wrapping_add(*b))
}

/// Place a BIOS ROM image in memory. With `base: None` it is mapped so that it ends at `FFFFF`
/// (8 KB at `FE000`, 64 KB at `F0000`, 128 KB at `E0000`), which is where the reset vector
/// lives. Sizes must be a power of two from 2 KB to 128 KB. The bytes are written with
/// [`Memory::load`], so make the area read-only afterwards if you want to (for
/// [`crate::FlatMemory`], see [`protect_rom_flat`]).
///
/// The image is data you supply at run time; this crate never contains a BIOS image.
pub fn load_rom<M: Memory, I: IoBus>(
    m: &mut Machine<M, I>,
    image: &[u8],
    base: Option<u32>,
) -> Result<RomInfo, RomError> {
    let len = image.len();
    if !(2048..=0x2_0000).contains(&len) || !len.is_power_of_two() {
        return Err(RomError::BadSize(len));
    }
    let base = base.unwrap_or(0x10_0000 - len as u32);
    if base < 0xC_0000 || base as usize + len > 0x10_0000 {
        return Err(RomError::BadBase { base, len });
    }
    m.mem.load(base, image);
    let s = sum(image);
    Ok(RomInfo {
        base,
        len,
        sum: s,
        checksum_ok: s == 0,
        covers_reset_vector: base as usize + len == 0x10_0000,
    })
}

/// Make a loaded ROM read-only in a [`crate::FlatMemory`] (CPU writes are ignored).
pub fn protect_rom_flat<I: IoBus>(m: &mut Machine<crate::FlatMemory, I>, info: &RomInfo) {
    m.mem.set_rom(info.base, info.base + info.len as u32);
}

/// Power-on reset: CPU registers cleared, `CS:IP = F000:FFF0` (physical `FFFF0`), IF = 0. See
/// [`Machine::power_on_reset`].
pub fn reset<M: Memory, I: IoBus>(m: &mut Machine<M, I>) {
    m.power_on_reset();
}

fn option_rom_len<M: Memory, I: IoBus>(m: &mut Machine<M, I>, seg: u16) -> Option<(usize, bool)> {
    if m.read8(seg, 0) != 0x55 || m.read8(seg, 1) != 0xAA {
        return None;
    }
    let len = m.read8(seg, 2) as usize * 512;
    if len == 0 {
        return None;
    }
    let base = seg as u32 * 16;
    let mut s = 0u8;
    for i in 0..len as u32 {
        s = s.wrapping_add(m.mem.read_u8(base + i));
    }
    Some((len, s == 0))
}

/// Place an option ROM image at segment `seg` (2 KB aligned, `C800`-`F3FF`), or with `None` in
/// the first free 2 KB slot. Validates the `55 AA` signature, the length byte and the checksum.
/// Returns the segment used. A real BIOS ROM does its own scan and will find it there.
pub fn load_option_rom<M: Memory, I: IoBus>(
    m: &mut Machine<M, I>,
    image: &[u8],
    seg: Option<u16>,
) -> Result<u16, RomError> {
    if image.len() < 3 || image[0] != 0x55 || image[1] != 0xAA || image[2] == 0 {
        return Err(RomError::NotOptionRom);
    }
    let len = image[2] as usize * 512;
    if image.len() < len {
        return Err(RomError::NotOptionRom);
    }
    if sum(&image[..len]) != 0 {
        return Err(RomError::BadChecksum);
    }
    let slots = slots_for(len);
    let seg = match seg {
        Some(s) => {
            if s % SLOT_PARAGRAPHS != 0
                || s < OPTION_ROM_START
                || s as u32 + slots as u32 * SLOT_PARAGRAPHS as u32 > OPTION_ROM_END as u32
            {
                return Err(RomError::BadSegment(s));
            }
            s
        }
        None => {
            let mut s = OPTION_ROM_START;
            loop {
                if s as u32 + slots as u32 * SLOT_PARAGRAPHS as u32 > OPTION_ROM_END as u32 {
                    return Err(RomError::NoSpace);
                }
                match option_rom_len(m, s) {
                    Some((l, _)) => s += (slots_for(l) as u16) * SLOT_PARAGRAPHS,
                    None => break,
                }
            }
            s
        }
    };
    m.mem.load(seg as u32 * 16, &image[..len]);
    Ok(seg)
}

/// Result for one option ROM found by [`scan_option_roms`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct OptionRomReport {
    /// Segment the ROM was found at.
    pub seg: u16,
    /// Declared length in bytes.
    pub len: usize,
    /// Checksum was zero. ROMs with a bad checksum are skipped (not initialised).
    pub checksum_ok: bool,
    /// How the init call ended: `Some(Stop::Returned)` when it returned normally, `None` if it
    /// was not called.
    pub init: Option<Stop>,
}

/// The standard option ROM scan: for each 2 KB slot from `C800` up to (not including) `F400`,
/// look for `55 AA`, take the length from byte 2 (512-byte units), verify the checksum, then
/// far-call `seg:0003` with a valid stack in place. DS is set to `0040`; all other registers
/// are saved and restored around the call. The scan continues after the ROM's length rounded up
/// to 2 KB. `h` is the [`Hooks`] used while the init code runs (normally the [`crate::bios::Bios`]).
/// `budget` is the instruction limit per init call; a call that does not return is abandoned
/// ([`Machine::abort_calls`]) and reported in `init`.
pub fn scan_option_roms<M: Memory, I: IoBus, H: Hooks<M, I>>(
    m: &mut Machine<M, I>,
    h: &mut H,
    budget: u64,
) -> Vec<OptionRomReport> {
    let mut out = Vec::new();
    let mut seg = OPTION_ROM_START;
    while seg < OPTION_ROM_END {
        let Some((len, ok)) = option_rom_len(m, seg) else {
            seg += SLOT_PARAGRAPHS;
            continue;
        };
        let mut rep = OptionRomReport {
            seg,
            len,
            checksum_ok: ok,
            init: None,
        };
        if ok {
            let saved = m.cpu.clone();
            m.cpu.set_ds(BDA_SEG);
            let s = m.call_far(h, seg, 3, budget);
            if s != Stop::Returned {
                m.abort_calls();
            }
            m.cpu = saved;
            rep.init = Some(s);
        }
        out.push(rep);
        seg = seg.saturating_add((slots_for(len) as u16) * SLOT_PARAGRAPHS);
    }
    out
}

fn slots_for(len: usize) -> usize {
    (len + 2047) / 2048
}
