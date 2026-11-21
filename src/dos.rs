//! A small, optional subset of DOS (INT 21h) and BIOS (INT 10h/16h/1Ah) services, enough for
//! console-style tools and library code that checks for a key press or prints a message.
//!
//! It is deliberately minimal: no file system, no memory manager. Call [`int21`] / [`bios`]
//! from your [`crate::Hooks::interrupt`] and fall back to your own handling when they return
//! `None`.
//!
//! ```
//! use x86_realmode::{dos, Hooks, IntAction, Machine, FlatMemory, NullIo};
//! struct Host { out: Vec<u8> }
//! impl dos::DosHost for Host {
//!     fn put_char(&mut self, c: u8) { self.out.push(c) }
//! }
//! impl Hooks<FlatMemory, NullIo> for Host {
//!     fn interrupt(&mut self, m: &mut Machine<FlatMemory, NullIo>, v: u8) -> IntAction {
//!         match v {
//!             0x21 => dos::int21(m, self).unwrap_or(IntAction::Chain),
//!             0x10 | 0x16 | 0x1A => dos::bios(m, self, v).unwrap_or(IntAction::Chain),
//!             _ => IntAction::Chain,
//!         }
//!     }
//! }
//! ```

use crate::io::IoBus;
use crate::machine::{IntAction, Machine};
use crate::memory::Memory;

/// `IntAction::Stop` code used for `INT 21h AH=4Ch` / `AH=00h` / `INT 20h`: `DOS_EXIT | exit code`.
pub const DOS_EXIT: u32 = 0x4C00;

/// Host side of the console and clock.
pub trait DosHost {
    /// Write one character to the console.
    fn put_char(&mut self, c: u8);
    /// Return a key if one is available (non-blocking). Default: none.
    fn poll_key(&mut self) -> Option<u8> {
        None
    }
    /// Return the next key without consuming it. Default: none.
    fn peek_key(&mut self) -> Option<u8> {
        None
    }
    /// Local date: (year, month 1-12, day 1-31, weekday 0=Sunday).
    fn date(&mut self) -> (u16, u8, u8, u8) {
        (1996, 1, 1, 1)
    }
    /// Local time: (hour, minute, second, hundredths).
    fn time(&mut self) -> (u8, u8, u8, u8) {
        (0, 0, 0, 0)
    }
    /// BIOS tick count since midnight (18.2065 Hz), for INT 1Ah AH=00h.
    fn ticks(&mut self) -> u32 {
        let (h, m, s, c) = self.time();
        let secs = h as u64 * 3600 + m as u64 * 60 + s as u64;
        ((secs * 100 + c as u64) * 1_193_180 / 65_536 / 100) as u32
    }
}

/// Service the subset of INT 21h this module knows. Returns `None` for functions it does not
/// implement (the registers are untouched in that case).
///
/// Implemented: 00h, 01h, 02h, 06h, 07h, 08h, 09h, 0Bh, 19h, 25h, 2Ah, 2Ch, 30h, 35h, 4Ch.
/// Blocking input functions (01h/07h/08h) return `IntAction::Stop(DOS_WAIT_KEY)` without
/// advancing when no key is available, so the host can wait and resume.
pub fn int21<M: Memory, I: IoBus, H: DosHost + ?Sized>(m: &mut Machine<M, I>, host: &mut H) -> Option<IntAction> {
    let ah = m.cpu.ah();
    match ah {
        0x00 => return Some(IntAction::Stop(DOS_EXIT)),
        0x01 | 0x07 | 0x08 => match host.poll_key() {
            Some(k) => {
                if ah == 0x01 {
                    host.put_char(k);
                }
                m.cpu.set_al(k);
            }
            None => {
                // rewind to the INT instruction so resuming retries it
                m.cpu.ip = m.cpu.ip.wrapping_sub(2);
                return Some(IntAction::Stop(DOS_WAIT_KEY));
            }
        },
        0x02 => {
            let c = m.cpu.dl();
            host.put_char(c);
            m.cpu.set_al(c);
        }
        0x06 => {
            if m.cpu.dl() == 0xFF {
                match host.poll_key() {
                    Some(k) => {
                        m.cpu.set_al(k);
                        m.cpu.set_zf(false);
                    }
                    None => {
                        m.cpu.set_al(0);
                        m.cpu.set_zf(true);
                    }
                }
            } else {
                let c = m.cpu.dl();
                host.put_char(c);
                m.cpu.set_al(c);
            }
        }
        0x09 => {
            let (ds, mut dx) = (m.cpu.ds(), m.cpu.dx());
            for _ in 0..0x10000 {
                let c = m.read8(ds, dx);
                if c == b'$' {
                    break;
                }
                host.put_char(c);
                dx = dx.wrapping_add(1);
            }
            m.cpu.set_al(b'$');
        }
        0x0B => {
            let v = if host.peek_key().is_some() { 0xFF } else { 0 };
            m.cpu.set_al(v);
        }
        0x19 => m.cpu.set_al(2),
        0x25 => {
            let v = m.cpu.al() as u16 * 4;
            let (dx, ds) = (m.cpu.dx(), m.cpu.ds());
            m.write16(0, v, dx);
            m.write16(0, v + 2, ds);
        }
        0x2A => {
            let (y, mo, d, wd) = host.date();
            m.cpu.set_cx(y);
            m.cpu.set_dh(mo);
            m.cpu.set_dl(d);
            m.cpu.set_al(wd);
        }
        0x2C => {
            let (h, mi, s, c) = host.time();
            m.cpu.set_ch(h);
            m.cpu.set_cl(mi);
            m.cpu.set_dh(s);
            m.cpu.set_dl(c);
        }
        0x30 => {
            m.cpu.set_ax(0x0005); // DOS 5.0
            m.cpu.set_bx(0);
            m.cpu.set_cx(0);
        }
        0x35 => {
            let v = m.cpu.al() as u16 * 4;
            let off = m.read16(0, v);
            let seg = m.read16(0, v + 2);
            m.cpu.set_bx(off);
            m.cpu.set_es(seg);
        }
        0x4C => return Some(IntAction::Stop(DOS_EXIT | m.cpu.al() as u32)),
        _ => return None,
    }
    Some(IntAction::Handled)
}

/// `IntAction::Stop` code returned when a blocking keyboard read has no key available.
/// CS:IP is left on the `INT` instruction, so `run` retries it.
pub const DOS_WAIT_KEY: u32 = 0x4B00_0000;

/// Service a few BIOS calls: INT 10h AH=0Eh (teletype) and AH=0Fh (video mode 3),
/// INT 16h AH=00h/01h (read/peek key, ZF=1 when none; AH scan code is reported as 0), INT 1Ah AH=00h (tick count).
/// Returns `None` for anything else.
pub fn bios<M: Memory, I: IoBus, H: DosHost + ?Sized>(
    m: &mut Machine<M, I>,
    host: &mut H,
    vector: u8,
) -> Option<IntAction> {
    let ah = m.cpu.ah();
    match (vector, ah) {
        (0x10, 0x0E) => host.put_char(m.cpu.al()),
        (0x10, 0x0F) => {
            m.cpu.set_ax(0x5003);
            m.cpu.set_bh(0);
        }
        (0x16, 0x00) | (0x16, 0x10) => match host.poll_key() {
            Some(k) => m.cpu.set_ax(k as u16),
            None => {
                m.cpu.ip = m.cpu.ip.wrapping_sub(2);
                return Some(IntAction::Stop(DOS_WAIT_KEY));
            }
        },
        (0x16, 0x01) | (0x16, 0x11) => match host.peek_key() {
            Some(k) => {
                m.cpu.set_ax(k as u16);
                m.cpu.set_zf(false);
            }
            None => m.cpu.set_zf(true),
        },
        (0x1A, 0x00) => {
            let t = host.ticks();
            m.cpu.set_cx((t >> 16) as u16);
            m.cpu.set_dx(t as u16);
            m.cpu.set_al(0);
        }
        _ => return None,
    }
    Some(IntAction::Handled)
}
