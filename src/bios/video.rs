//! INT 10h: text-mode video services over the BDA state and video RAM at `B800`/`B000`.

use super::host::BiosHost;
use super::layout::{bda, BDA_SEG};
use super::Bios;
use crate::io::IoBus;
use crate::machine::Machine;
use crate::memory::Memory;

const BLANK: u16 = 0x0720;

pub(super) fn init_state<M: Memory, I: IoBus>(m: &mut Machine<M, I>, mono: bool) {
    set_mode_state(m, if mono { 7 } else { 3 });
    clear_vram(m);
    m.write16(BDA_SEG, bda::CURSOR_SHAPE, 0x0607);
}

fn set_mode_state<M: Memory, I: IoBus>(m: &mut Machine<M, I>, mode: u8) {
    let cols: u16 = if matches!(mode, 0 | 1 | 4 | 5) { 40 } else { 80 };
    let size: u16 = if cols == 40 { 0x0800 } else { 0x1000 };
    m.write8(BDA_SEG, bda::VID_MODE, mode);
    m.write16(BDA_SEG, bda::VID_COLS, cols);
    m.write16(BDA_SEG, bda::VID_PAGE_SIZE, size);
    m.write16(BDA_SEG, bda::VID_PAGE_OFF, 0);
    m.write8(BDA_SEG, bda::VID_PAGE, 0);
    m.write8(BDA_SEG, bda::VID_ROWS, 24);
    m.write16(BDA_SEG, bda::CRTC, if mode == 7 { 0x3B4 } else { 0x3D4 });
    for p in 0..8 {
        m.write16(BDA_SEG, bda::CURSOR + 2 * p, 0);
    }
}

fn vram_seg<M: Memory, I: IoBus>(m: &mut Machine<M, I>) -> u16 {
    let mode = m.read8(BDA_SEG, bda::VID_MODE);
    let base = if mode == 7 { 0xB000 } else { 0xB800 };
    let off = m.read16(BDA_SEG, bda::VID_PAGE_OFF);
    base + off / 16
}

fn clear_vram<M: Memory, I: IoBus>(m: &mut Machine<M, I>) {
    let mode = m.read8(BDA_SEG, bda::VID_MODE);
    let base: u16 = if mode == 7 { 0xB000 } else { 0xB800 };
    let words = if mode == 7 { 0x800 } else { 0x2000 };
    for i in 0..words {
        m.write16(base, i * 2, BLANK);
    }
}

fn cols<M: Memory, I: IoBus>(m: &mut Machine<M, I>) -> u16 {
    m.read16(BDA_SEG, bda::VID_COLS)
}

fn page<M: Memory, I: IoBus>(m: &mut Machine<M, I>) -> u8 {
    m.read8(BDA_SEG, bda::VID_PAGE) & 7
}

fn get_cursor<M: Memory, I: IoBus>(m: &mut Machine<M, I>, pg: u8) -> (u8, u8) {
    let w = m.read16(BDA_SEG, bda::CURSOR + 2 * pg as u16);
    ((w >> 8) as u8, w as u8)
}

fn set_cursor<M: Memory, I: IoBus>(m: &mut Machine<M, I>, pg: u8, row: u8, col: u8) {
    m.write16(BDA_SEG, bda::CURSOR + 2 * pg as u16, (row as u16) << 8 | col as u16);
}

fn cell_off<M: Memory, I: IoBus>(m: &mut Machine<M, I>, row: u8, col: u8) -> u16 {
    (row as u16 * cols(m) + col as u16) * 2
}

/// Scroll the window (top, left)-(bottom, right) of the active page; `lines == 0` clears it.
fn scroll<M: Memory, I: IoBus>(m: &mut Machine<M, I>, up: bool, lines: u8, attr: u8, tl: (u8, u8), br: (u8, u8)) {
    let seg = vram_seg(m);
    let rows = m.read8(BDA_SEG, bda::VID_ROWS).max(24) as u16 + 1;
    let c = cols(m);
    let (top, left) = (tl.0 as u16, tl.1 as u16);
    let bottom = (br.0 as u16).min(rows - 1);
    let right = (br.1 as u16).min(c - 1);
    if top > bottom || left > right {
        return;
    }
    let height = bottom - top + 1;
    let n = if lines == 0 || lines as u16 >= height {
        height
    } else {
        lines as u16
    };
    let blank = (attr as u16) << 8 | 0x20;
    let clear_all = lines == 0 || lines as u16 >= height;
    if !clear_all {
        for i in 0..(height - n) {
            let (dst, src) = if up {
                (top + i, top + i + n)
            } else {
                (bottom - i, bottom - i - n)
            };
            for x in left..=right {
                let v = m.read16(seg, (src * c + x) * 2);
                m.write16(seg, (dst * c + x) * 2, v);
            }
        }
    }
    let (start, count) = if clear_all {
        (top, height)
    } else if up {
        (bottom + 1 - n, n)
    } else {
        (top, n)
    };
    for r in start..start + count {
        for x in left..=right {
            m.write16(seg, (r * c + x) * 2, blank);
        }
    }
}

/// Write a character (with `attr` or keeping the cell's attribute) at the cell.
fn put_cell<M: Memory, I: IoBus>(m: &mut Machine<M, I>, row: u8, col: u8, ch: u8, attr: Option<u8>) {
    let seg = vram_seg(m);
    let off = cell_off(m, row, col);
    let a = match attr {
        Some(a) => a,
        None => (m.read16(seg, off) >> 8) as u8,
    };
    m.write16(seg, off, (a as u16) << 8 | ch as u16);
}

/// Teletype output of one character on page `pg` at its cursor; scrolls at the bottom.
fn teletype<M: Memory, I: IoBus>(m: &mut Machine<M, I>, pg: u8, ch: u8, attr: Option<u8>) {
    let (mut row, mut col) = get_cursor(m, pg);
    let rows = m.read8(BDA_SEG, bda::VID_ROWS).max(24) + 1;
    let c = cols(m) as u8;
    match ch {
        0x07 => {}
        0x08 => col = col.saturating_sub(1),
        0x0A => row += 1,
        0x0D => col = 0,
        _ => {
            put_cell(m, row, col, ch, attr);
            col += 1;
            if col >= c {
                col = 0;
                row += 1;
            }
        }
    }
    if row >= rows {
        row = rows - 1;
        scroll(m, true, 1, 0x07, (0, 0), (rows - 1, c - 1));
    }
    set_cursor(m, pg, row, col);
}

pub(super) fn int10<H: BiosHost, M: Memory, I: IoBus>(b: &mut Bios<H>, m: &mut Machine<M, I>) {
    let ah = m.cpu.ah();
    let pg = page(m);
    match ah {
        0x00 => {
            let al = m.cpu.al();
            set_mode_state(m, al & 0x7F);
            if al & 0x80 == 0 {
                clear_vram(m);
            }
        }
        0x01 => {
            let cx = m.cpu.cx();
            m.write16(BDA_SEG, bda::CURSOR_SHAPE, cx);
        }
        0x02 => {
            let bh = m.cpu.bh() & 7;
            let (dh, dl) = (m.cpu.dh(), m.cpu.dl());
            set_cursor(m, bh, dh, dl);
        }
        0x03 => {
            let bh = m.cpu.bh() & 7;
            let (r, c) = get_cursor(m, bh);
            let shape = m.read16(BDA_SEG, bda::CURSOR_SHAPE);
            m.cpu.set_dh(r);
            m.cpu.set_dl(c);
            m.cpu.set_cx(shape);
        }
        0x05 => {
            let al = m.cpu.al() & 7;
            let size = m.read16(BDA_SEG, bda::VID_PAGE_SIZE);
            m.write8(BDA_SEG, bda::VID_PAGE, al);
            m.write16(BDA_SEG, bda::VID_PAGE_OFF, size.wrapping_mul(al as u16));
        }
        0x06 | 0x07 => {
            let (al, bh) = (m.cpu.al(), m.cpu.bh());
            let tl = (m.cpu.ch(), m.cpu.cl());
            let br = (m.cpu.dh(), m.cpu.dl());
            scroll(m, ah == 0x06, al, bh, tl, br);
        }
        0x08 => {
            let (r, c) = get_cursor(m, pg);
            let seg = vram_seg(m);
            let off = cell_off(m, r, c);
            let w = m.read16(seg, off);
            m.cpu.set_ax(w);
        }
        0x09 | 0x0A => {
            let (r, c) = get_cursor(m, pg);
            let (al, bl) = (m.cpu.al(), m.cpu.bl());
            let n = m.cpu.cx();
            let total = cols(m) * 25;
            let start = r as u16 * cols(m) + c as u16;
            let seg = vram_seg(m);
            for i in 0..n {
                let idx = start + i;
                if idx >= total {
                    break;
                }
                let off = idx * 2;
                let a = if ah == 0x09 {
                    bl
                } else {
                    (m.read16(seg, off) >> 8) as u8
                };
                m.write16(seg, off, (a as u16) << 8 | al as u16);
            }
        }
        0x0E => {
            let al = m.cpu.al();
            b.host.put_char(al);
            teletype(m, pg, al, None);
        }
        0x0F => {
            let mode = m.read8(BDA_SEG, bda::VID_MODE);
            let c = cols(m) as u8;
            m.cpu.set_al(mode);
            m.cpu.set_ah(c);
            m.cpu.set_bh(pg);
        }
        0x13 => {
            let al = m.cpu.al();
            let bl = m.cpu.bl();
            let bh = m.cpu.bh() & 7;
            let n = m.cpu.cx();
            let (dh, dl) = (m.cpu.dh(), m.cpu.dl());
            let (es, mut bp) = (m.cpu.es(), m.cpu.bp());
            let saved = get_cursor(m, bh);
            set_cursor(m, bh, dh, dl);
            for _ in 0..n {
                let ch = m.read8(es, bp);
                bp = bp.wrapping_add(1);
                let attr = if al & 2 != 0 {
                    let a = m.read8(es, bp);
                    bp = bp.wrapping_add(1);
                    a
                } else {
                    bl
                };
                b.host.put_char(ch);
                teletype(m, bh, ch, Some(attr));
            }
            if al & 1 == 0 {
                set_cursor(m, bh, saved.0, saved.1);
            }
        }
        // palette, pixels, EGA/VGA queries (12h, 1Ah): unsupported on an XT, registers untouched
        _ => {}
    }
}
