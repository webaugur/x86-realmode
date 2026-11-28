//! Rust implementations of the BIOS services other than video.

use super::disk::{DiskError, Geometry, SECTOR};
use super::host::BiosHost;
use super::layout::*;
use super::Bios;
use crate::cpu::flags;
use crate::io::IoBus;
use crate::machine::{HookAction, Machine, Return};
use crate::memory::Memory;

// ---------------------------------------------------------------- keyboard buffer (BDA)

pub(super) fn kb_push<M: Memory, I: IoBus>(m: &mut Machine<M, I>, key: u16) -> bool {
    let start = m.read16(BDA_SEG, bda::KB_START);
    let end = m.read16(BDA_SEG, bda::KB_END);
    let head = m.read16(BDA_SEG, bda::KB_HEAD);
    let tail = m.read16(BDA_SEG, bda::KB_TAIL);
    let mut next = tail + 2;
    if next >= end {
        next = start;
    }
    if next == head {
        return false;
    }
    m.write16(BDA_SEG, tail, key);
    m.write16(BDA_SEG, bda::KB_TAIL, next);
    true
}

fn kb_peek<M: Memory, I: IoBus>(m: &mut Machine<M, I>) -> Option<u16> {
    let head = m.read16(BDA_SEG, bda::KB_HEAD);
    let tail = m.read16(BDA_SEG, bda::KB_TAIL);
    if head == tail {
        None
    } else {
        Some(m.read16(BDA_SEG, head))
    }
}

fn kb_pop<M: Memory, I: IoBus>(m: &mut Machine<M, I>) -> Option<u16> {
    let k = kb_peek(m)?;
    let start = m.read16(BDA_SEG, bda::KB_START);
    let end = m.read16(BDA_SEG, bda::KB_END);
    let mut head = m.read16(BDA_SEG, bda::KB_HEAD) + 2;
    if head >= end {
        head = start;
    }
    m.write16(BDA_SEG, bda::KB_HEAD, head);
    Some(k)
}

fn drain_host_keys<H: BiosHost, M: Memory, I: IoBus>(b: &mut Bios<H>, m: &mut Machine<M, I>) {
    while let Some((scan, ascii)) = b.host.poll_key() {
        if !kb_push(m, (scan as u16) << 8 | ascii as u16) {
            break;
        }
    }
}

/// INT 09h: pull pending host keys into the BDA buffer.
pub(super) fn keyboard_irq<H: BiosHost, M: Memory, I: IoBus>(b: &mut Bios<H>, m: &mut Machine<M, I>) {
    drain_host_keys(b, m);
}

/// INT 08h: advance the tick counter (INT 1Ch is chained by the stub code).
pub(super) fn timer_tick<M: Memory, I: IoBus>(m: &mut Machine<M, I>) {
    let t = m.read32(BDA_SEG, bda::TICKS).wrapping_add(1);
    if t >= 0x0018_00B0 {
        m.write32(BDA_SEG, bda::TICKS, 0);
        m.write8(BDA_SEG, bda::MIDNIGHT, 1);
    } else {
        m.write32(BDA_SEG, bda::TICKS, t);
    }
    let c = m.read8(BDA_SEG, bda::FD_MOTOR_COUNT);
    if c > 0 {
        m.write8(BDA_SEG, bda::FD_MOTOR_COUNT, c - 1);
        if c == 1 {
            let f = m.read8(BDA_SEG, bda::FD_MOTOR);
            m.write8(BDA_SEG, bda::FD_MOTOR, f & 0xF0);
        }
    }
}

/// INT 16h. Blocking reads halt the CPU on the stub until a key arrives (IRQ 1).
pub(super) fn int16<H: BiosHost, M: Memory, I: IoBus>(b: &mut Bios<H>, m: &mut Machine<M, I>) -> HookAction {
    let ah = m.cpu.ah();
    match ah {
        0x00 | 0x10 => {
            if kb_peek(m).is_none() {
                drain_host_keys(b, m);
            }
            match kb_pop(m) {
                Some(k) => {
                    m.cpu.set_ax(k);
                }
                None => {
                    // `STI; HLT` on the stub: resumes (and retries) when IRQ 1 is raised.
                    m.cpu.flags |= flags::IF;
                    m.halted = true;
                    return HookAction::Resume;
                }
            }
        }
        0x01 | 0x11 => {
            if kb_peek(m).is_none() {
                drain_host_keys(b, m);
            }
            match kb_peek(m) {
                Some(k) => {
                    m.cpu.set_ax(k);
                    m.cpu.set_zf(false);
                }
                None => m.cpu.set_zf(true),
            }
        }
        0x02 => {
            let f = m.read8(BDA_SEG, bda::KB_FLAGS1);
            m.cpu.set_al(f);
        }
        0x12 => {
            let f1 = m.read8(BDA_SEG, bda::KB_FLAGS1);
            let f2 = m.read8(BDA_SEG, bda::KB_FLAGS2);
            m.cpu.set_al(f1);
            m.cpu.set_ah(f2);
        }
        0x05 => {
            let cx = m.cpu.cx();
            let ok = kb_push(m, cx);
            m.cpu.set_al(if ok { 0 } else { 1 });
        }
        _ => {}
    }
    HookAction::Return(Return::IretKeepFlags)
}

// ---------------------------------------------------------------- INT 13h

fn set_status<M: Memory, I: IoBus>(m: &mut Machine<M, I>, drive: u8, st: u8) {
    let off = if drive >= 0x80 { bda::HD_STATUS } else { bda::FD_STATUS };
    m.write8(BDA_SEG, off, st);
    m.cpu.set_ah(st);
    m.cpu.set_cf(st != 0);
}

fn err_code(e: DiskError) -> u8 {
    match e {
        DiskError::NotFound => 0x04,
        DiskError::WriteProtected => 0x03,
        DiskError::Failed => 0x20,
    }
}

pub(super) fn int13<H: BiosHost, M: Memory, I: IoBus>(b: &mut Bios<H>, m: &mut Machine<M, I>) {
    let ah = m.cpu.ah();
    let drive = m.cpu.dl();
    let hdd = drive >= 0x80;
    let geo = b.host.disk(drive).map(|d| d.geometry());
    let Some(geo) = geo else {
        // no such drive
        let st = if ah == 0x01 {
            m.read8(BDA_SEG, if hdd { bda::HD_STATUS } else { bda::FD_STATUS })
        } else if hdd {
            0x07
        } else {
            0x80
        };
        if ah == 0x08 {
            m.cpu.set_dl(0);
        }
        set_status(m, drive, st);
        return;
    };
    match ah {
        0x00 | 0x0D | 0x10 | 0x11 | 0x0C | 0x14 => set_status(m, drive, 0),
        0x01 => {
            let off = if hdd { bda::HD_STATUS } else { bda::FD_STATUS };
            let st = m.read8(BDA_SEG, off);
            m.cpu.set_al(st);
            m.cpu.set_ah(st);
            m.cpu.set_cf(st != 0);
        }
        0x02 | 0x03 | 0x04 => chs_transfer(b, m, ah, drive, geo),
        0x05 => set_status(m, drive, 0),
        0x08 => {
            let ncyl = geo.cylinders.saturating_sub(1);
            m.cpu.set_ch(ncyl as u8);
            m.cpu.set_cl(geo.sectors & 0x3F | ((ncyl >> 2) as u8 & 0xC0));
            m.cpu.set_dh(geo.heads - 1);
            let count = if hdd {
                m.read8(BDA_SEG, bda::HD_COUNT).max(1)
            } else {
                (b.cfg.floppies).max(1)
            };
            m.cpu.set_dl(count);
            if hdd {
                m.cpu.set_bl(0);
            } else {
                m.cpu.set_bl(geo.floppy_type());
                m.cpu.set_es(0xF000);
                m.cpu.set_di(DPT_ADDR);
            }
            set_status(m, drive, 0);
            m.cpu.set_ax(0);
        }
        0x15 => {
            if hdd {
                let n = geo.total_sectors();
                m.cpu.set_cx((n >> 16) as u16);
                m.cpu.set_dx(n as u16);
                set_status(m, drive, 0);
                m.cpu.set_ah(3);
            } else {
                set_status(m, drive, 0);
                m.cpu.set_ah(1);
            }
        }
        0x16 if !hdd => {
            let changed = b.host.disk(drive).map(|d| d.changed()).unwrap_or(false);
            if changed {
                set_status(m, drive, 0x06);
            } else {
                set_status(m, drive, 0);
            }
        }
        _ => set_status(m, drive, 0x01),
    }
}

fn chs_transfer<H: BiosHost, M: Memory, I: IoBus>(
    b: &mut Bios<H>,
    m: &mut Machine<M, I>,
    ah: u8,
    drive: u8,
    geo: Geometry,
) {
    let count = m.cpu.al();
    let cl = m.cpu.cl();
    let cyl = m.cpu.ch() as u16 | ((cl as u16 & 0xC0) << 2);
    let sector = cl & 0x3F;
    let head = m.cpu.dh();
    let (es, bx) = (m.cpu.es(), m.cpu.bx());
    let fail = |m: &mut Machine<M, I>, code: u8| {
        set_status(m, drive, code);
        m.cpu.set_al(0);
    };
    if count == 0 {
        return fail(m, 0x01);
    }
    let Some(lba) = geo.lba(cyl, head, sector) else {
        return fail(m, 0x04);
    };
    if sector as u32 + count as u32 - 1 > geo.sectors as u32 {
        return fail(m, 0x04);
    }
    let phys = es as u32 * 16 + bx as u32;
    if ah != 0x04 && (phys & 0xFFFF) + count as u32 * SECTOR as u32 > 0x1_0000 {
        return fail(m, 0x09); // DMA boundary error
    }
    let mut buf = [0u8; SECTOR];
    for i in 0..count as u32 {
        let addr = phys + i * SECTOR as u32;
        let Some(disk) = b.host.disk(drive) else {
            return fail(m, 0x80);
        };
        let r = match ah {
            0x02 | 0x04 => disk.read_sector(lba + i, &mut buf),
            _ => {
                for (k, byte) in buf.iter_mut().enumerate() {
                    *byte = m.mem.read_u8(addr + k as u32);
                }
                b.host.disk(drive).unwrap().write_sector(lba + i, &buf)
            }
        };
        match r {
            Ok(()) => {
                if ah == 0x02 {
                    for (k, byte) in buf.iter().enumerate() {
                        m.mem.write_u8(addr + k as u32, *byte);
                    }
                }
            }
            Err(e) => {
                set_status(m, drive, err_code(e));
                m.cpu.set_al(i as u8);
                return;
            }
        }
    }
    set_status(m, drive, 0);
    m.cpu.set_al(count);
}

// ---------------------------------------------------------------- INT 14h / 15h / 17h / 1Ah

pub(super) fn int14<H: BiosHost, M: Memory, I: IoBus>(b: &mut Bios<H>, m: &mut Machine<M, I>) {
    let port = m.cpu.dx();
    let present = port < 4 && m.read16(BDA_SEG, bda::COM + 2 * port) != 0;
    if present && b.host.serial(&mut m.cpu, port as u8) {
        return;
    }
    // timeout / not ready
    m.cpu.set_ah(0x80);
    m.cpu.set_al(0);
}

pub(super) fn int15<H: BiosHost, M: Memory, I: IoBus>(b: &mut Bios<H>, m: &mut Machine<M, I>) {
    let at = b.cfg.at_services || b.cfg.model_id == 0xFC;
    match m.cpu.ah() {
        0x86 if at => {
            let us = (m.cpu.cx() as u32) << 16 | m.cpu.dx() as u32;
            b.host.delay_us(us);
            m.cpu.set_cf(false);
            m.cpu.set_ah(0);
        }
        0x88 => {
            m.cpu.set_ax(b.cfg.ext_kb);
            m.cpu.set_cf(false);
        }
        0xC0 => {
            m.cpu.set_es(0xF000);
            m.cpu.set_bx(SYSCFG_ADDR);
            m.cpu.set_ah(0);
            m.cpu.set_cf(false);
        }
        0x4F if at => m.cpu.set_cf(true), // keyboard intercept: process the key normally
        _ => {
            m.cpu.set_ah(0x86);
            m.cpu.set_cf(true);
        }
    }
}

pub(super) fn int17<H: BiosHost, M: Memory, I: IoBus>(b: &mut Bios<H>, m: &mut Machine<M, I>) {
    let port = m.cpu.dx();
    if port >= 3 || m.read16(BDA_SEG, bda::LPT + 2 * port) == 0 {
        m.cpu.set_ah(0x01);
        return;
    }
    let p = port as u8;
    let st = match m.cpu.ah() {
        0x00 => b.host.printer_write(p, m.cpu.al()),
        0x01 => b.host.printer_init(p),
        0x02 => b.host.printer_status(p),
        _ => return,
    };
    m.cpu.set_ah(st);
}

fn bcd(v: u8) -> u8 {
    (v / 10) << 4 | (v % 10)
}

pub(super) fn int1a<H: BiosHost, M: Memory, I: IoBus>(b: &mut Bios<H>, m: &mut Machine<M, I>) {
    match m.cpu.ah() {
        0x00 => {
            let t = m.read32(BDA_SEG, bda::TICKS);
            let mid = m.read8(BDA_SEG, bda::MIDNIGHT);
            m.write8(BDA_SEG, bda::MIDNIGHT, 0);
            m.cpu.set_cx((t >> 16) as u16);
            m.cpu.set_dx(t as u16);
            m.cpu.set_al(mid);
        }
        0x01 => {
            let t = (m.cpu.cx() as u32) << 16 | m.cpu.dx() as u32;
            m.write32(BDA_SEG, bda::TICKS, t);
            m.write8(BDA_SEG, bda::MIDNIGHT, 0);
            m.cpu.set_ah(0);
        }
        0x02 => match b.host.rtc() {
            Some(t) => {
                m.cpu.set_ch(bcd(t.hour));
                m.cpu.set_cl(bcd(t.minute));
                m.cpu.set_dh(bcd(t.second));
                m.cpu.set_dl(0);
                m.cpu.set_cf(false);
            }
            None => m.cpu.set_cf(true),
        },
        0x04 => match b.host.rtc() {
            Some(t) => {
                m.cpu.set_ch(bcd((t.year / 100) as u8));
                m.cpu.set_cl(bcd((t.year % 100) as u8));
                m.cpu.set_dh(bcd(t.month));
                m.cpu.set_dl(bcd(t.day));
                m.cpu.set_cf(false);
            }
            None => m.cpu.set_cf(true),
        },
        0x03 | 0x05 => {
            let has = b.host.rtc().is_some();
            m.cpu.set_cf(!has);
        }
        0x06 | 0x07 | 0x09 | 0x0A | 0x0B => m.cpu.set_cf(true),
        _ => {}
    }
}

// ---------------------------------------------------------------- INT 19h

/// Load the boot sector of the first bootable drive in `boot_order` to `0000:7C00` and jump to
/// it with `DL` = drive. Falls back to stopping with [`STOP_NO_BOOT`].
pub(super) fn bootstrap<H: BiosHost, M: Memory, I: IoBus>(b: &mut Bios<H>, m: &mut Machine<M, I>) -> HookAction {
    let order = b.cfg.boot_order;
    for drive in order {
        let mut buf = [0u8; SECTOR];
        let ok = matches!(b.host.disk(drive).map(|d| d.read_sector(0, &mut buf)), Some(Ok(())));
        if ok && buf[510] == 0x55 && buf[511] == 0xAA {
            m.write_bytes(0, 0x7C00, &buf);
            m.cpu.regs = [0; 8];
            m.cpu.set_dl(drive);
            m.cpu.set_ss(0);
            m.cpu.set_sp(0x7C00);
            m.cpu.set_ds(0);
            m.cpu.set_es(0);
            m.cpu.set_cs(0);
            m.cpu.ip = 0x7C00;
            m.cpu.flags = (m.cpu.flags & !(flags::ARITH | flags::TF | flags::DF)) | flags::IF;
            return HookAction::Resume;
        }
    }
    HookAction::Stop(STOP_NO_BOOT)
}
