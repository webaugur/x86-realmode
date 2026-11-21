//! Instruction decoder and executor.
//!
//! Decoding is a single `match` on the opcode byte (compiled to a jump table); no allocation
//! happens per instruction. Arithmetic is written once for 8/16/32-bit operand sizes.

use crate::cpu::flags::*;
use crate::cpu::CpuModel;
use crate::io::IoBus;
use crate::machine::{BusyWait, Hooks, Machine, Stop};
use crate::memory::Memory;

const ES: u8 = 0;
const SS: u8 = 2;
const DS: u8 = 3;

const fn parity_table() -> [u8; 256] {
    let mut t = [0u8; 256];
    let mut i = 0;
    while i < 256 {
        if (i as u8).count_ones() % 2 == 0 {
            t[i] = PF as u8;
        }
        i += 1;
    }
    t
}
static PARITY: [u8; 256] = parity_table();

/// Approximate 8086 base clocks per opcode (register operands, taken branches). Memory
/// operands add 8 in `modrm`. This is for timing-loop accounting, not bus accuracy.
const fn cycle_table() -> [u8; 256] {
    let mut t = [3u8; 256];
    let mut i = 0;
    while i < 256 {
        t[i] = match i {
            0x06 | 0x0E | 0x16 | 0x1E | 0x50..=0x57 | 0x9C => 11,
            0x07 | 0x17 | 0x1F | 0x58..=0x5F | 0x9D | 0x8F => 8,
            0x27 | 0x2F | 0x37 | 0x3F => 4,
            0x70..=0x7F => 4,
            0xEB | 0xE9 => 15,
            0x88..=0x8B | 0x8C | 0x8E => 2,
            0xA0..=0xA3 => 10,
            0xA4..=0xA7 | 0xAA..=0xAF => 18,
            0xB0..=0xBF => 4,
            0xC2 | 0xC3 => 20,
            0xCA | 0xCB => 34,
            0xCC | 0xCD => 51,
            0xCF => 32,
            0xD4 => 83,
            0xD5 => 60,
            0xD7 => 11,
            0xE0..=0xE3 => 6,
            0xE4..=0xE7 | 0xEC..=0xEF => 10,
            0xE8 => 19,
            0x9A => 28,
            0xEA => 15,
            0xF6 | 0xF7 => 3,
            0xFE | 0xFF => 3,
            _ => 3,
        };
        i += 1;
    }
    t
}
static CYCLES: [u8; 256] = cycle_table();

#[inline]
fn mask(sz: u8) -> u32 {
    match sz {
        1 => 0xFF,
        2 => 0xFFFF,
        _ => 0xFFFF_FFFF,
    }
}
#[inline]
fn sign(sz: u8) -> u32 {
    1u32 << (sz as u32 * 8 - 1)
}
#[inline]
fn sext(sz: u8, v: u32) -> i64 {
    match sz {
        1 => v as u8 as i8 as i64,
        2 => v as u16 as i16 as i64,
        _ => v as i32 as i64,
    }
}
#[inline]
fn szp(sz: u8, r: u32) -> u32 {
    let mut f = PARITY[(r & 0xFF) as usize] as u32;
    if r & mask(sz) == 0 {
        f |= ZF;
    }
    if r & sign(sz) != 0 {
        f |= SF;
    }
    f
}

#[derive(Clone, Copy)]
pub(crate) struct Pfx {
    seg: Option<u8>,
    rep: u8,
    osz: u8,
}

#[derive(Clone, Copy)]
pub(crate) struct Rm {
    reg: u8,
    rm: u8,
    mem: bool,
    seg: u8,
    off: u16,
}

type R = Result<(), Stop>;

impl<M: Memory, I: IoBus> Machine<M, I> {
    // ---------------- fetch ----------------
    #[inline]
    fn fetch8(&mut self) -> u8 {
        let ip = self.cpu.ip;
        let v = self.read8(self.cpu.sregs[1], ip);
        self.cpu.ip = ip.wrapping_add(1);
        v
    }
    #[inline]
    fn fetch16(&mut self) -> u16 {
        let ip = self.cpu.ip;
        let v = self.read16(self.cpu.sregs[1], ip);
        self.cpu.ip = ip.wrapping_add(2);
        v
    }
    #[inline]
    fn fetch_sz(&mut self, sz: u8) -> u32 {
        match sz {
            1 => self.fetch8() as u32,
            2 => self.fetch16() as u32,
            _ => {
                let lo = self.fetch16() as u32;
                lo | (self.fetch16() as u32) << 16
            }
        }
    }
    #[inline]
    fn fetch_simm8(&mut self) -> u32 {
        self.fetch8() as i8 as i32 as u32
    }

    // ---------------- memory by segment index ----------------
    #[inline]
    fn mrd(&mut self, s: u8, off: u16, sz: u8) -> u32 {
        let sv = self.cpu.sregs[s as usize];
        match sz {
            1 => self.read8(sv, off) as u32,
            2 => self.read16(sv, off) as u32,
            _ => self.read32(sv, off),
        }
    }
    #[inline]
    fn mwr(&mut self, s: u8, off: u16, sz: u8, v: u32) {
        let sv = self.cpu.sregs[s as usize];
        match sz {
            1 => self.write8(sv, off, v as u8),
            2 => self.write16(sv, off, v as u16),
            _ => self.write32(sv, off, v),
        }
    }
    #[inline]
    fn push(&mut self, sz: u8, v: u32) {
        if sz == 4 {
            self.push16((v >> 16) as u16);
            self.push16(v as u16);
        } else {
            self.push16(v as u16);
        }
    }
    #[inline]
    fn pop(&mut self, sz: u8) -> u32 {
        if sz == 4 {
            let lo = self.pop16() as u32;
            lo | (self.pop16() as u32) << 16
        } else {
            self.pop16() as u32
        }
    }

    // ---------------- ModRM ----------------
    #[inline]
    fn modrm(&mut self, p: &Pfx) -> Rm {
        let b = self.fetch8();
        let md = b >> 6;
        let reg = (b >> 3) & 7;
        let rm = b & 7;
        if md == 3 {
            return Rm {
                reg,
                rm,
                mem: false,
                seg: 0,
                off: 0,
            };
        }
        let c = &self.cpu;
        let (bx, bp, si, di) = (c.bx(), c.bp(), c.si(), c.di());
        let (mut off, mut dseg) = match rm {
            0 => (bx.wrapping_add(si), DS),
            1 => (bx.wrapping_add(di), DS),
            2 => (bp.wrapping_add(si), SS),
            3 => (bp.wrapping_add(di), SS),
            4 => (si, DS),
            5 => (di, DS),
            6 => (bp, SS),
            _ => (bx, DS),
        };
        match md {
            0 if rm == 6 => {
                off = self.fetch16();
                dseg = DS;
            }
            1 => off = off.wrapping_add(self.fetch8() as i8 as u16),
            2 => off = off.wrapping_add(self.fetch16()),
            _ => {}
        }
        self.cycles += 8;
        Rm {
            reg,
            rm,
            mem: true,
            seg: p.seg.unwrap_or(dseg),
            off,
        }
    }
    #[inline]
    fn rd(&mut self, m: &Rm, sz: u8) -> u32 {
        if m.mem {
            self.mrd(m.seg, m.off, sz)
        } else {
            self.cpu.reg(sz, m.rm as usize)
        }
    }
    #[inline]
    fn wr(&mut self, m: &Rm, sz: u8, v: u32) {
        if m.mem {
            self.mwr(m.seg, m.off, sz, v)
        } else {
            self.cpu.set_reg(sz, m.rm as usize, v)
        }
    }

    // ---------------- flags / ALU ----------------
    #[inline]
    fn setf(&mut self, keep: u32, f: u32) {
        self.cpu.flags = (self.cpu.flags & keep) | f;
    }
    #[inline]
    fn add_f(&mut self, sz: u8, a: u32, b: u32, c: u32) -> u32 {
        let m = mask(sz);
        let full = a as u64 + b as u64 + c as u64;
        let r = full as u32 & m;
        let mut f = szp(sz, r);
        if full > m as u64 {
            f |= CF;
        }
        if (a ^ r) & (b ^ r) & sign(sz) != 0 {
            f |= OF;
        }
        if (a ^ b ^ r) & 0x10 != 0 {
            f |= AF;
        }
        self.setf(!ARITH, f);
        r
    }
    #[inline]
    fn sub_f(&mut self, sz: u8, a: u32, b: u32, c: u32) -> u32 {
        let m = mask(sz);
        let r = a.wrapping_sub(b).wrapping_sub(c) & m;
        let mut f = szp(sz, r);
        if b as u64 + c as u64 > a as u64 {
            f |= CF;
        }
        if (a ^ b) & (a ^ r) & sign(sz) != 0 {
            f |= OF;
        }
        if (a ^ b ^ r) & 0x10 != 0 {
            f |= AF;
        }
        self.setf(!ARITH, f);
        r
    }
    #[inline]
    fn logic_f(&mut self, sz: u8, r: u32) -> u32 {
        let r = r & mask(sz);
        self.setf(!ARITH, szp(sz, r));
        r
    }
    /// ADD OR ADC SBB AND SUB XOR CMP. Returns the result (for CMP: the result of the subtraction,
    /// which the caller must not store).
    #[inline]
    fn alu(&mut self, op: u8, sz: u8, a: u32, b: u32) -> u32 {
        let c = self.cpu.flags & CF;
        match op {
            0 => self.add_f(sz, a, b, 0),
            1 => self.logic_f(sz, a | b),
            2 => self.add_f(sz, a, b, c),
            3 => self.sub_f(sz, a, b, c),
            4 => self.logic_f(sz, a & b),
            5 | 7 => self.sub_f(sz, a, b, 0),
            _ => self.logic_f(sz, a ^ b),
        }
    }
    #[inline]
    fn inc_f(&mut self, sz: u8, a: u32) -> u32 {
        let c = self.cpu.flags & CF;
        let r = self.add_f(sz, a, 1, 0);
        self.cpu.flags = (self.cpu.flags & !CF) | c;
        r
    }
    #[inline]
    fn dec_f(&mut self, sz: u8, a: u32) -> u32 {
        let c = self.cpu.flags & CF;
        let r = self.sub_f(sz, a, 1, 0);
        self.cpu.flags = (self.cpu.flags & !CF) | c;
        r
    }

    fn cond(&self, c: u8) -> bool {
        let f = self.cpu.flags;
        let r = match c >> 1 {
            0 => f & OF != 0,
            1 => f & CF != 0,
            2 => f & ZF != 0,
            3 => f & (CF | ZF) != 0,
            4 => f & SF != 0,
            5 => f & PF != 0,
            6 => (f & SF != 0) != (f & OF != 0),
            _ => f & ZF != 0 || ((f & SF != 0) != (f & OF != 0)),
        };
        r != (c & 1 != 0)
    }

    /// Group 2 shifts/rotates, bit by bit (exact for every count, including 8086 counts > width).
    fn shift(&mut self, op: u8, sz: u8, v: u32, count: u32) -> u32 {
        let count = if self.model >= CpuModel::I80186 {
            count & 0x1F
        } else {
            count
        };
        if count == 0 {
            return v;
        }
        let m = mask(sz);
        let s = sign(sz);
        let mut v = v & m;
        let mut cf = self.cpu.flags & CF != 0;
        let mut of = self.cpu.flags & OF != 0;
        let mut fl = self.cpu.flags;
        match op {
            0 => {
                for _ in 0..count {
                    cf = v & s != 0;
                    v = ((v << 1) | cf as u32) & m;
                }
                of = (v & s != 0) != cf;
            }
            1 => {
                for _ in 0..count {
                    cf = v & 1 != 0;
                    v = (v >> 1) | if cf { s } else { 0 };
                }
                of = (v & s != 0) != (v & (s >> 1) != 0);
            }
            2 => {
                for _ in 0..count {
                    let c = v & s != 0;
                    v = ((v << 1) | cf as u32) & m;
                    cf = c;
                }
                of = (v & s != 0) != cf;
            }
            3 => {
                for _ in 0..count {
                    of = (v & s != 0) != cf;
                    let c = v & 1 != 0;
                    v = (v >> 1) | if cf { s } else { 0 };
                    cf = c;
                }
            }
            6 if self.model == CpuModel::I8086 => {
                // SETMO (undocumented 8086 /6): result = all ones
                v = m;
                cf = false;
                of = false;
                fl &= !AF;
            }
            4 | 6 => {
                for _ in 0..count {
                    cf = v & s != 0;
                    v = (v << 1) & m;
                }
                of = (v & s != 0) != cf;
            }
            5 => {
                for _ in 0..count {
                    of = v & s != 0;
                    cf = v & 1 != 0;
                    v >>= 1;
                }
            }
            _ => {
                for _ in 0..count {
                    cf = v & 1 != 0;
                    v = (v >> 1) | (v & s);
                }
                of = false;
            }
        }
        if op >= 4 {
            fl = (fl & !(SF | ZF | PF)) | szp(sz, v);
        }
        fl = (fl & !(CF | OF)) | if cf { CF } else { 0 } | if of { OF } else { 0 };
        self.cpu.flags = fl;
        self.cycles += 4 * count as u64;
        v
    }

    // ---------------- interrupts from instructions ----------------
    fn fault<H: Hooks<M, I>>(&mut self, h: &mut H, vector: u8) -> R {
        // 8086: the pushed IP is the next instruction; 80186+: the faulting instruction.
        let ip = if self.model == CpuModel::I8086 {
            self.cpu.ip
        } else {
            self.start_ip
        };
        self.interrupt(h, vector, ip)
    }
    fn invalid<H: Hooks<M, I>>(&mut self, h: &mut H, opcode: u16) -> R {
        if self.invalid_opcode_int6 && self.model >= CpuModel::I80186 {
            let ip = self.start_ip;
            return self.interrupt(h, 6, ip);
        }
        Err(Stop::InvalidOpcode {
            cs: self.cpu.cs(),
            ip: self.start_ip,
            opcode,
        })
    }

    // ---------------- string instructions ----------------
    fn string_op(&mut self, op: u8, sz: u8, p: &Pfx) {
        let src = p.seg.unwrap_or(DS);
        let d = if self.cpu.flags & DF != 0 {
            (sz as u16).wrapping_neg()
        } else {
            sz as u16
        };
        let cmp = matches!(op, 0xA6 | 0xA7 | 0xAE | 0xAF);
        let mut n: u64 = 0;
        loop {
            if p.rep != 0 && self.cpu.cx() == 0 {
                break;
            }
            let si = self.cpu.si();
            let di = self.cpu.di();
            match op {
                0xA4 | 0xA5 => {
                    let v = self.mrd(src, si, sz);
                    self.mwr(ES, di, sz, v);
                    self.cpu.set_si(si.wrapping_add(d));
                    self.cpu.set_di(di.wrapping_add(d));
                }
                0xA6 | 0xA7 => {
                    let a = self.mrd(src, si, sz);
                    let b = self.mrd(ES, di, sz);
                    self.sub_f(sz, a, b, 0);
                    self.cpu.set_si(si.wrapping_add(d));
                    self.cpu.set_di(di.wrapping_add(d));
                }
                0xAA | 0xAB => {
                    let v = self.cpu.reg(sz, 0);
                    self.mwr(ES, di, sz, v);
                    self.cpu.set_di(di.wrapping_add(d));
                }
                0xAC | 0xAD => {
                    let v = self.mrd(src, si, sz);
                    self.cpu.set_reg(sz, 0, v);
                    self.cpu.set_si(si.wrapping_add(d));
                }
                0xAE | 0xAF => {
                    let a = self.cpu.reg(sz, 0);
                    let b = self.mrd(ES, di, sz);
                    self.sub_f(sz, a, b, 0);
                    self.cpu.set_di(di.wrapping_add(d));
                }
                0x6C | 0x6D => {
                    let port = self.cpu.dx();
                    let v = match sz {
                        1 => self.io.in8(port) as u32,
                        2 => self.io.in16(port) as u32,
                        _ => self.io.in32(port),
                    };
                    self.mwr(ES, di, sz, v);
                    self.cpu.set_di(di.wrapping_add(d));
                }
                _ => {
                    let port = self.cpu.dx();
                    let v = self.mrd(src, si, sz);
                    match sz {
                        1 => self.io.out8(port, v as u8),
                        2 => self.io.out16(port, v as u16),
                        _ => self.io.out32(port, v),
                    }
                    self.cpu.set_si(si.wrapping_add(d));
                }
            }
            n += 1;
            if p.rep == 0 {
                break;
            }
            let cx = self.cpu.cx().wrapping_sub(1);
            self.cpu.set_cx(cx);
            if cmp {
                let z = self.cpu.flags & ZF != 0;
                if (p.rep == 0xF3 && !z) || (p.rep == 0xF2 && z) {
                    break;
                }
            }
        }
        self.cycles += 17 * n;
    }

    // ---------------- BCD ----------------
    fn bcd(&mut self, op: u8) {
        let al = self.cpu.al();
        let af = self.cpu.flags & AF != 0;
        let cf = self.cpu.flags & CF != 0;
        match op {
            0x27 | 0x2F => {
                // DAA / DAS
                // CF ends up set by the second adjustment only (Intel pseudocode: else CF=0).
                let mut r = al;
                let sub = op == 0x2F;
                let naf = (al & 0x0F) > 9 || af;
                if naf {
                    r = if sub { r.wrapping_sub(6) } else { r.wrapping_add(6) };
                }
                let hi_lim = if self.model == CpuModel::I8086 && af {
                    0x9F
                } else {
                    0x99
                };
                let ncf = al > hi_lim || cf;
                if ncf {
                    r = if sub {
                        r.wrapping_sub(0x60)
                    } else {
                        r.wrapping_add(0x60)
                    };
                }
                self.cpu.set_al(r);
                let mut f = szp(1, r as u32);
                if ncf {
                    f |= CF;
                }
                if naf {
                    f |= AF;
                }
                // OF is undefined; compute it like an 8-bit add/sub of the correction
                let ofl = if sub {
                    (al ^ r) & al & 0x80 != 0
                } else {
                    (al ^ r) & r & 0x80 != 0
                };
                if ofl {
                    f |= OF;
                }
                self.setf(!ARITH, f);
            }
            _ => {
                // AAA / AAS
                let sub = op == 0x3F;
                let mut ax = self.cpu.ax();
                let adj = (al & 0x0F) > 9 || af;
                if adj {
                    if self.model == CpuModel::I8086 {
                        let nal = if sub { al.wrapping_sub(6) } else { al.wrapping_add(6) };
                        let nah = if sub {
                            ((ax >> 8) as u8).wrapping_sub(1)
                        } else {
                            ((ax >> 8) as u8).wrapping_add(1)
                        };
                        ax = (nah as u16) << 8 | nal as u16;
                    } else if sub {
                        ax = ax.wrapping_sub(6);
                        ax = ax.wrapping_sub(0x100);
                    } else {
                        ax = ax.wrapping_add(0x106);
                    }
                }
                ax &= 0xFF0F;
                self.cpu.set_ax(ax);
                let mut f = szp(1, ax as u32 & 0xFF);
                if adj {
                    f |= AF | CF;
                }
                self.setf(!ARITH, f);
            }
        }
    }

    // ---------------- MUL / DIV ----------------
    fn muldiv<H: Hooks<M, I>>(&mut self, h: &mut H, op: u8, sz: u8, src: u32, rep: bool) -> R {
        let bits = sz as u32 * 8;
        let m = mask(sz) as u64;
        let acc_lo = self.cpu.reg(sz, 0) as u64;
        let acc_hi = if sz == 1 {
            (self.cpu.ah()) as u64
        } else {
            self.cpu.reg(sz, 2) as u64
        };
        match op {
            4 | 5 => {
                let (lo, hi, ovf) = if op == 4 {
                    let r = acc_lo * src as u64;
                    (r & m, (r >> bits) & m, (r >> bits) != 0)
                } else {
                    let r = sext(sz, acc_lo as u32) * sext(sz, src);
                    let lo = r as u64 & m;
                    (lo, (r >> bits) as u64 & m, r != sext(sz, lo as u32))
                };
                if sz == 1 {
                    self.cpu.set_ax(((hi << 8) | lo) as u16);
                } else {
                    self.cpu.set_reg(sz, 0, lo as u32);
                    self.cpu.set_reg(sz, 2, hi as u32);
                }
                let mut f = szp(sz, lo as u32);
                if ovf {
                    f |= CF | OF;
                }
                self.setf(!ARITH, f);
                self.cycles += if sz == 1 { 70 } else { 118 };
                Ok(())
            }
            _ => {
                self.cycles += if sz == 1 { 80 } else { 144 };
                let dividend = (acc_hi << bits) | acc_lo;
                if src == 0 {
                    return self.fault(h, 0);
                }
                let (q, r) = if op == 6 {
                    let q = dividend / src as u64;
                    if q > m {
                        return self.fault(h, 0);
                    }
                    (q, dividend % src as u64)
                } else {
                    let total = bits * 2;
                    let a = ((dividend << (64 - total)) as i64) >> (64 - total);
                    let d = sext(sz, src);
                    let q = a.wrapping_div(d);
                    let r = a.wrapping_rem(d);
                    let max = (m >> 1) as i64;
                    let min = if self.model == CpuModel::I8086 { -max } else { -max - 1 };
                    if q > max || q < min {
                        return self.fault(h, 0);
                    }
                    // 8088 microcode quirk: a REP prefix negates the IDIV quotient.
                    let q = if rep && self.model == CpuModel::I8086 { -q } else { q };
                    (q as u64 & m, r as u64 & m)
                };
                if sz == 1 {
                    self.cpu.set_ax(((r << 8) | q) as u16);
                } else {
                    self.cpu.set_reg(sz, 0, q as u32);
                    self.cpu.set_reg(sz, 2, r as u32);
                }
                Ok(())
            }
        }
    }

    fn imul3(&mut self, sz: u8, a: u32, b: u32) -> u32 {
        let r = sext(sz, a) * sext(sz, b);
        let lo = r as u32 & mask(sz);
        let mut f = szp(sz, lo);
        if r != sext(sz, lo) {
            f |= CF | OF;
        }
        self.setf(!ARITH, f);
        self.cycles += 25;
        lo
    }

    fn load_far_ptr(&mut self, p: &Pfx, osz: u8, sreg: u8) -> Result<(), u16> {
        let m = self.modrm(p);
        if !m.mem {
            return Err(0);
        }
        let off = self.mrd(m.seg, m.off, osz);
        let seg = self.mrd(m.seg, m.off.wrapping_add(osz as u16), 2) as u16;
        self.cpu.set_reg(osz, m.reg as usize, off);
        self.cpu.sregs[sreg as usize] = seg;
        Ok(())
    }

    fn jump_rel(&mut self, rel: u32) {
        self.cpu.ip = self.cpu.ip.wrapping_add(rel as u16);
    }

    // ---------------- main dispatch ----------------
    pub(crate) fn exec<H: Hooks<M, I>>(&mut self, h: &mut H) -> R {
        let is386 = self.model == CpuModel::I80386;
        let is186 = self.model >= CpuModel::I80186;
        let mut p = Pfx {
            seg: None,
            rep: 0,
            osz: 2,
        };
        let mut op;
        let mut nprefix = 0u32;
        loop {
            op = self.fetch8();
            match op {
                0x26 | 0x2E | 0x36 | 0x3E => p.seg = Some((op >> 3) & 3),
                0x64 | 0x65 if is386 => p.seg = Some(op - 0x60),
                0xF2 | 0xF3 => p.rep = op,
                0xF0 => {}
                0xF1 if !is386 => {}
                0x66 if is386 => p.osz = 4,
                0x67 if is386 => {
                    return Err(Stop::Unsupported {
                        cs: self.cpu.cs(),
                        ip: self.start_ip,
                        what: "address-size prefix (67h)",
                    })
                }
                _ => break,
            }
            nprefix += 1;
            if nprefix > 14 && is386 {
                return self.invalid(h, op as u16);
            }
        }
        self.cycles += CYCLES[op as usize] as u64 + 2 * nprefix as u64;
        let osz = p.osz;

        // 8086 aliases of undefined opcodes
        if !is186 {
            op = match op {
                0x60..=0x6F => op + 0x10,
                0xC0 | 0xC1 => op + 2,
                0xC8 | 0xC9 => op + 2,
                _ => op,
            };
        }

        match op {
            // ALU r/m forms
            0x00..=0x3F if op & 7 < 6 && op & 0xC0 == 0 => {
                let alu_op = op >> 3;
                let sz = if op & 1 == 0 { 1 } else { osz };
                match op & 7 {
                    0..=3 => {
                        let m = self.modrm(&p);
                        let r = self.cpu.reg(sz, m.reg as usize);
                        let x = self.rd(&m, sz);
                        if op & 2 == 0 {
                            let v = self.alu(alu_op, sz, x, r);
                            if alu_op != 7 {
                                self.wr(&m, sz, v);
                            }
                        } else {
                            let v = self.alu(alu_op, sz, r, x);
                            if alu_op != 7 {
                                self.cpu.set_reg(sz, m.reg as usize, v);
                            }
                        }
                    }
                    _ => {
                        let imm = self.fetch_sz(sz);
                        let a = self.cpu.reg(sz, 0);
                        let v = self.alu(alu_op, sz, a, imm);
                        if alu_op != 7 {
                            self.cpu.set_reg(sz, 0, v);
                        }
                    }
                }
            }
            0x06 | 0x0E | 0x16 | 0x1E => {
                let v = self.cpu.sregs[(op >> 3) as usize] as u32;
                self.push(osz, v);
            }
            0x07 | 0x17 | 0x1F => {
                let v = self.pop(osz) as u16;
                self.cpu.sregs[(op >> 3) as usize] = v;
                if op == 0x17 {
                    self.inhibit_irq = true;
                }
            }
            0x0F => {
                if self.model == CpuModel::I80186 {
                    return self.invalid(h, op as u16);
                } else if !is186 {
                    // POP CS (8086 only)
                    let v = self.pop16();
                    self.cpu.set_cs(v);
                } else {
                    return self.exec_0f(h, &p);
                }
            }
            0x27 | 0x2F | 0x37 | 0x3F => self.bcd(op),
            0x40..=0x47 => {
                let i = (op & 7) as usize;
                let v = self.cpu.reg(osz, i);
                let v = self.inc_f(osz, v);
                self.cpu.set_reg(osz, i, v);
            }
            0x48..=0x4F => {
                let i = (op & 7) as usize;
                let v = self.cpu.reg(osz, i);
                let v = self.dec_f(osz, v);
                self.cpu.set_reg(osz, i, v);
            }
            0x50..=0x57 => {
                let i = (op & 7) as usize;
                let v = if i == 4 && self.model == CpuModel::I8086 {
                    self.cpu.sp().wrapping_sub(2) as u32
                } else {
                    self.cpu.reg(osz, i)
                };
                self.push(osz, v);
            }
            0x58..=0x5F => {
                let v = self.pop(osz);
                self.cpu.set_reg(osz, (op & 7) as usize, v);
            }
            0x60 => {
                let sp = self.cpu.reg(osz, 4);
                for i in 0..8 {
                    let v = if i == 4 { sp } else { self.cpu.reg(osz, i) };
                    self.push(osz, v);
                }
                self.cycles += 36;
            }
            0x61 => {
                for i in (0..8).rev() {
                    let v = self.pop(osz);
                    if i != 4 {
                        self.cpu.set_reg(osz, i, v);
                    }
                }
                self.cycles += 51;
            }
            0x62 => {
                let m = self.modrm(&p);
                if !m.mem {
                    return self.invalid(h, op as u16);
                }
                let idx = sext(osz, self.cpu.reg(osz, m.reg as usize));
                let lo = sext(osz, self.mrd(m.seg, m.off, osz));
                let hi = sext(osz, self.mrd(m.seg, m.off.wrapping_add(osz as u16), osz));
                if idx < lo || idx > hi {
                    let ip = self.start_ip;
                    return self.interrupt(h, 5, ip);
                }
            }
            0x68 => {
                let v = self.fetch_sz(osz);
                self.push(osz, v);
            }
            0x6A => {
                let v = self.fetch_simm8();
                self.push(osz, v);
            }
            0x69 | 0x6B => {
                let m = self.modrm(&p);
                let a = self.rd(&m, osz);
                let b = if op == 0x69 {
                    self.fetch_sz(osz)
                } else {
                    self.fetch_simm8()
                };
                let r = self.imul3(osz, a, b);
                self.cpu.set_reg(osz, m.reg as usize, r);
            }
            0x6C | 0x6E => self.string_op(op, 1, &p),
            0x6D | 0x6F => self.string_op(op, osz, &p),
            0x70..=0x7F => {
                let d = self.fetch_simm8();
                if self.cond(op & 0xF) {
                    self.jump_rel(d);
                    self.cycles += 12;
                }
            }
            0x80..=0x83 => {
                let sz = if op & 1 == 0 { 1 } else { osz };
                let m = self.modrm(&p);
                let a = self.rd(&m, sz);
                let b = if op == 0x83 {
                    self.fetch_simm8() & mask(sz)
                } else {
                    self.fetch_sz(sz)
                };
                let v = self.alu(m.reg, sz, a, b);
                if m.reg != 7 {
                    self.wr(&m, sz, v);
                }
            }
            0x84 | 0x85 => {
                let sz = if op & 1 == 0 { 1 } else { osz };
                let m = self.modrm(&p);
                let a = self.rd(&m, sz);
                let b = self.cpu.reg(sz, m.reg as usize);
                self.logic_f(sz, a & b);
            }
            0x86 | 0x87 => {
                let sz = if op & 1 == 0 { 1 } else { osz };
                let m = self.modrm(&p);
                let a = self.rd(&m, sz);
                let b = self.cpu.reg(sz, m.reg as usize);
                self.wr(&m, sz, b);
                self.cpu.set_reg(sz, m.reg as usize, a);
            }
            0x88..=0x8B => {
                let sz = if op & 1 == 0 { 1 } else { osz };
                let m = self.modrm(&p);
                if op & 2 == 0 {
                    let v = self.cpu.reg(sz, m.reg as usize);
                    self.wr(&m, sz, v);
                } else {
                    let v = self.rd(&m, sz);
                    self.cpu.set_reg(sz, m.reg as usize, v);
                }
            }
            0x8C => {
                let m = self.modrm(&p);
                let s = if is186 { m.reg } else { m.reg & 3 };
                if s > 5 || (!is386 && s > 3) {
                    return self.invalid(h, op as u16);
                }
                let v = self.cpu.sregs[s as usize] as u32;
                // register destination with 66h zero-extends; memory store is always 16-bit
                let sz = if m.mem { 2 } else { osz };
                self.wr(&m, sz, v);
            }
            0x8D => {
                let m = self.modrm(&p);
                if !m.mem {
                    return self.invalid(h, op as u16);
                }
                self.cpu.set_reg(osz, m.reg as usize, m.off as u32);
            }
            0x8E => {
                let m = self.modrm(&p);
                let s = if is186 { m.reg } else { m.reg & 3 };
                if s > 5 || (!is386 && s > 3) || (is186 && s == 1) {
                    return self.invalid(h, op as u16);
                }
                let v = self.rd(&m, 2) as u16;
                self.cpu.sregs[s as usize] = v;
                if s == 2 {
                    self.inhibit_irq = true;
                }
            }
            0x8F => {
                let m = self.modrm(&p);
                if m.reg != 0 && is186 {
                    return self.invalid(h, op as u16);
                }
                let v = self.pop(osz);
                self.wr(&m, osz, v);
            }
            0x90 => {}
            0x91..=0x97 => {
                let i = (op & 7) as usize;
                let a = self.cpu.reg(osz, 0);
                let b = self.cpu.reg(osz, i);
                self.cpu.set_reg(osz, 0, b);
                self.cpu.set_reg(osz, i, a);
            }
            0x98 => {
                if osz == 4 {
                    self.cpu.regs[0] = self.cpu.ax() as i16 as i32 as u32;
                } else {
                    self.cpu.set_ax(self.cpu.al() as i8 as i16 as u16);
                }
            }
            0x99 => {
                if osz == 4 {
                    self.cpu.regs[2] = if self.cpu.regs[0] & 0x8000_0000 != 0 { !0 } else { 0 };
                } else {
                    self.cpu.set_dx(if self.cpu.ax() & 0x8000 != 0 { 0xFFFF } else { 0 });
                }
            }
            0x9A => {
                let off = self.fetch_sz(osz);
                let seg = self.fetch16();
                let cs = self.cpu.cs() as u32;
                self.push(osz, cs);
                let ip = self.cpu.ip as u32;
                self.push(osz, ip);
                self.cpu.set_cs(seg);
                self.cpu.ip = off as u16;
            }
            0x9B => {}
            0x9C => {
                let f = self.normalize_flags(self.cpu.flags);
                let f = if osz == 4 { f & 0x0003_7FD5 | 2 } else { f & 0xFFFF };
                self.push(osz, f);
            }
            0x9D => {
                let v = self.pop(osz);
                let v = if osz == 4 {
                    v
                } else {
                    (self.cpu.flags & 0xFFFF_0000) | v
                };
                self.cpu.flags = self.normalize_flags(v);
                self.inhibit_irq = true;
            }
            0x9E => {
                let ah = self.cpu.ah() as u32;
                self.cpu.flags = (self.cpu.flags & !0xD5) | (ah & 0xD5);
            }
            0x9F => {
                let f = self.normalize_flags(self.cpu.flags);
                self.cpu.set_ah(f as u8);
            }
            0xA0..=0xA3 => {
                let sz = if op & 1 == 0 { 1 } else { osz };
                let off = self.fetch16();
                let s = p.seg.unwrap_or(DS);
                if op & 2 == 0 {
                    let v = self.mrd(s, off, sz);
                    self.cpu.set_reg(sz, 0, v);
                } else {
                    let v = self.cpu.reg(sz, 0);
                    self.mwr(s, off, sz, v);
                }
            }
            0xA4 | 0xA6 | 0xAA | 0xAC | 0xAE => self.string_op(op, 1, &p),
            0xA5 | 0xA7 | 0xAB | 0xAD | 0xAF => self.string_op(op, osz, &p),
            0xA8 | 0xA9 => {
                let sz = if op & 1 == 0 { 1 } else { osz };
                let imm = self.fetch_sz(sz);
                let a = self.cpu.reg(sz, 0);
                self.logic_f(sz, a & imm);
            }
            0xB0..=0xB7 => {
                let v = self.fetch8();
                self.cpu.set_reg8((op & 7) as usize, v);
            }
            0xB8..=0xBF => {
                let v = self.fetch_sz(osz);
                self.cpu.set_reg(osz, (op & 7) as usize, v);
            }
            0xC0 | 0xC1 | 0xD0..=0xD3 => {
                let sz = if op & 1 == 0 { 1 } else { osz };
                let m = self.modrm(&p);
                let v = self.rd(&m, sz);
                let count = match op {
                    0xC0 | 0xC1 => self.fetch8() as u32,
                    0xD0 | 0xD1 => 1,
                    _ => self.cpu.cl() as u32,
                };
                let r = self.shift(m.reg, sz, v, count);
                self.wr(&m, sz, r);
            }
            0xC2 | 0xC3 => {
                let n = if op == 0xC2 { self.fetch16() } else { 0 };
                self.cpu.ip = self.pop(osz) as u16;
                let sp = self.cpu.sp().wrapping_add(n);
                self.cpu.set_sp(sp);
            }
            0xC4 | 0xC5 => {
                let s = if op == 0xC4 { ES } else { DS };
                if self.load_far_ptr(&p, osz, s).is_err() {
                    return self.invalid(h, op as u16);
                }
            }
            0xC6 | 0xC7 => {
                let sz = if op & 1 == 0 { 1 } else { osz };
                let m = self.modrm(&p);
                if m.reg != 0 && is186 {
                    return self.invalid(h, op as u16);
                }
                let v = self.fetch_sz(sz);
                self.wr(&m, sz, v);
            }
            0xC8 => {
                let size = self.fetch16();
                let level = self.fetch8() & 31;
                let bp = self.cpu.reg(osz, 5);
                self.push(osz, bp);
                let frame = self.cpu.sp();
                if level > 0 {
                    let mut bp = self.cpu.bp();
                    for _ in 1..level {
                        bp = bp.wrapping_sub(osz as u16);
                        let v = self.mrd(SS, bp, osz);
                        self.push(osz, v);
                    }
                    self.push(osz, frame as u32);
                }
                self.cpu.set_bp(frame);
                let sp = self.cpu.sp().wrapping_sub(size);
                self.cpu.set_sp(sp);
                self.cycles += 15 + 16 * level as u64;
            }
            0xC9 => {
                let bp = self.cpu.bp();
                self.cpu.set_sp(bp);
                let v = self.pop(osz);
                self.cpu.set_reg(osz, 5, v);
            }
            0xCA | 0xCB => {
                let n = if op == 0xCA { self.fetch16() } else { 0 };
                self.cpu.ip = self.pop(osz) as u16;
                let cs = self.pop(osz) as u16;
                self.cpu.set_cs(cs);
                let sp = self.cpu.sp().wrapping_add(n);
                self.cpu.set_sp(sp);
            }
            0xCC => {
                let ip = self.cpu.ip;
                return self.interrupt(h, 3, ip);
            }
            0xCD => {
                let v = self.fetch8();
                let ip = self.cpu.ip;
                return self.interrupt(h, v, ip);
            }
            0xCE => {
                if self.cpu.flags & OF != 0 {
                    let ip = self.cpu.ip;
                    return self.interrupt(h, 4, ip);
                }
            }
            0xCF => {
                self.cpu.ip = self.pop(osz) as u16;
                let cs = self.pop(osz) as u16;
                self.cpu.set_cs(cs);
                let f = self.pop(osz);
                let f = if osz == 4 {
                    f
                } else {
                    (self.cpu.flags & 0xFFFF_0000) | f
                };
                self.cpu.flags = self.normalize_flags(f);
            }
            0xD4 => {
                let base = self.fetch8();
                if base == 0 {
                    if self.model == CpuModel::I8086 {
                        // the 8088 updates SF/ZF/PF as for a zero result before faulting
                        self.setf(!(SF | ZF | PF), szp(1, 0));
                    }
                    return self.fault(h, 0);
                }
                let al = self.cpu.al();
                self.cpu.set_ah(al / base);
                self.cpu.set_al(al % base);
                let f = szp(1, (al % base) as u32);
                self.setf(!ARITH, f);
            }
            0xD5 => {
                let base = self.fetch8();
                let al = self.cpu.al();
                let prod = self.cpu.ah().wrapping_mul(base);
                let r = self.add_f(1, al as u32, prod as u32, 0) as u8;
                self.cpu.set_ax(r as u16);
            }
            0xD6 => {
                let v = if self.cpu.flags & CF != 0 { 0xFF } else { 0 };
                self.cpu.set_al(v);
            }
            0xD7 => {
                let s = p.seg.unwrap_or(DS);
                let off = self.cpu.bx().wrapping_add(self.cpu.al() as u16);
                let v = self.mrd(s, off, 1) as u8;
                self.cpu.set_al(v);
            }
            0xD8..=0xDF => {
                // ESC (x87): no coprocessor present; decode and ignore the operand.
                let _ = self.modrm(&p);
            }
            0xE0..=0xE2 => {
                let d = self.fetch8() as i8;
                let cx = self.cpu.cx();
                if op == 0xE2 && d == -2 && osz == 2 {
                    let lin = self.lin(self.cpu.cs(), self.start_ip);
                    if self.busy_loop != Some(lin) {
                        let n = if cx == 0 { 0x1_0000 } else { cx as u32 };
                        let (cs, ip) = (self.cpu.cs(), self.start_ip);
                        match h.busy_wait(self, cs, ip, n) {
                            BusyWait::Skip => {
                                self.cpu.set_cx(0);
                                self.cycles += 17 * (n as u64 - 1);
                                return Ok(());
                            }
                            BusyWait::Emulate => self.busy_loop = Some(lin),
                        }
                    }
                }
                let cx = cx.wrapping_sub(1);
                self.cpu.set_cx(cx);
                let z = self.cpu.flags & ZF != 0;
                let take = cx != 0
                    && match op {
                        0xE0 => !z,
                        0xE1 => z,
                        _ => true,
                    };
                if take {
                    self.jump_rel(d as i32 as u32);
                    self.cycles += 11;
                } else {
                    self.busy_loop = None;
                }
            }
            0xE3 => {
                let d = self.fetch_simm8();
                if self.cpu.cx() == 0 {
                    self.jump_rel(d);
                    self.cycles += 12;
                }
            }
            0xE4 | 0xE5 | 0xEC | 0xED => {
                let port = if op & 8 == 0 {
                    self.fetch8() as u16
                } else {
                    self.cpu.dx()
                };
                if op & 1 == 0 {
                    let v = self.io.in8(port);
                    self.cpu.set_al(v);
                } else if osz == 4 {
                    self.cpu.regs[0] = self.io.in32(port);
                } else {
                    let v = self.io.in16(port);
                    self.cpu.set_ax(v);
                }
            }
            0xE6 | 0xE7 | 0xEE | 0xEF => {
                let port = if op & 8 == 0 {
                    self.fetch8() as u16
                } else {
                    self.cpu.dx()
                };
                if op & 1 == 0 {
                    let v = self.cpu.al();
                    self.io.out8(port, v);
                } else if osz == 4 {
                    let v = self.cpu.regs[0];
                    self.io.out32(port, v);
                } else {
                    let v = self.cpu.ax();
                    self.io.out16(port, v);
                }
            }
            0xE8 => {
                let rel = self.fetch_sz(osz);
                let ip = self.cpu.ip as u32;
                self.push(osz, ip);
                self.jump_rel(rel);
            }
            0xE9 => {
                let rel = self.fetch_sz(osz);
                self.jump_rel(rel);
            }
            0xEA => {
                let off = self.fetch_sz(osz);
                let seg = self.fetch16();
                self.cpu.set_cs(seg);
                self.cpu.ip = off as u16;
            }
            0xEB => {
                let d = self.fetch_simm8();
                self.jump_rel(d);
            }
            0xF1 => {
                let ip = self.cpu.ip;
                return self.interrupt(h, 1, ip);
            }
            0xF4 => {
                self.halted = true;
                self.instructions += 1;
                return Err(Stop::Halted);
            }
            0xF5 => self.cpu.flags ^= CF,
            0xF6 | 0xF7 => {
                let sz = if op & 1 == 0 { 1 } else { osz };
                let m = self.modrm(&p);
                let v = self.rd(&m, sz);
                match m.reg {
                    0 | 1 => {
                        if m.reg == 1 && is186 {
                            return self.invalid(h, op as u16);
                        }
                        let imm = self.fetch_sz(sz);
                        self.logic_f(sz, v & imm);
                    }
                    2 => self.wr(&m, sz, !v & mask(sz)),
                    3 => {
                        let r = self.sub_f(sz, 0, v, 0);
                        self.wr(&m, sz, r);
                    }
                    r => self.muldiv(h, r, sz, v, p.rep != 0)?,
                }
            }
            0xF8 => self.cpu.flags &= !CF,
            0xF9 => self.cpu.flags |= CF,
            0xFA => self.cpu.flags &= !IF,
            0xFB => {
                if self.cpu.flags & IF == 0 {
                    self.inhibit_irq = true;
                }
                self.cpu.flags |= IF;
            }
            0xFC => self.cpu.flags &= !DF,
            0xFD => self.cpu.flags |= DF,
            0xFE => {
                let m = self.modrm(&p);
                let v = self.rd(&m, 1);
                let r = match m.reg {
                    0 => self.inc_f(1, v),
                    1 => self.dec_f(1, v),
                    _ => return self.invalid(h, op as u16),
                };
                self.wr(&m, 1, r);
            }
            0xFF => {
                let m = self.modrm(&p);
                match m.reg {
                    0 | 1 => {
                        let v = self.rd(&m, osz);
                        let r = if m.reg == 0 {
                            self.inc_f(osz, v)
                        } else {
                            self.dec_f(osz, v)
                        };
                        self.wr(&m, osz, r);
                    }
                    2 => {
                        let t = self.rd(&m, osz);
                        let ip = self.cpu.ip as u32;
                        self.push(osz, ip);
                        self.cpu.ip = t as u16;
                        self.cycles += 16;
                    }
                    4 => {
                        self.cpu.ip = self.rd(&m, osz) as u16;
                        self.cycles += 11;
                    }
                    3 | 5 => {
                        if !m.mem {
                            return self.invalid(h, op as u16);
                        }
                        let off = self.mrd(m.seg, m.off, osz);
                        let seg = self.mrd(m.seg, m.off.wrapping_add(osz as u16), 2) as u16;
                        if m.reg == 3 {
                            let cs = self.cpu.cs() as u32;
                            self.push(osz, cs);
                            let ip = self.cpu.ip as u32;
                            self.push(osz, ip);
                            self.cycles += 37;
                        } else {
                            self.cycles += 24;
                        }
                        self.cpu.set_cs(seg);
                        self.cpu.ip = off as u16;
                    }
                    6 | 7 => {
                        if m.reg == 7 && is186 {
                            return self.invalid(h, op as u16);
                        }
                        let v = if !m.mem && m.rm == 4 && self.model == CpuModel::I8086 {
                            self.cpu.sp().wrapping_sub(2) as u32
                        } else {
                            self.rd(&m, osz)
                        };
                        self.push(osz, v);
                    }
                    _ => unreachable!(),
                }
            }
            _ => return self.invalid(h, op as u16),
        }
        Ok(())
    }

    /// Two-byte (`0F xx`) opcodes, 80286/80386 real mode.
    fn exec_0f<H: Hooks<M, I>>(&mut self, h: &mut H, p: &Pfx) -> R {
        let op = self.fetch8();
        let code = 0x0F00 | op as u16;
        let is386 = self.model == CpuModel::I80386;
        let osz = p.osz;
        if !is386 && op != 0x01 {
            return self.invalid(h, code);
        }
        match op {
            0x01 => {
                let m = self.modrm(p);
                match m.reg {
                    4 => {
                        // SMSW: real mode, PE=0. 286 reports reserved bits set.
                        let v = if self.model == CpuModel::I80286 { 0xFFF0 } else { 0x0010 };
                        self.wr(&m, 2, v);
                    }
                    _ => {
                        return Err(Stop::Unsupported {
                            cs: self.cpu.cs(),
                            ip: self.start_ip,
                            what: "system instruction (0F 01)",
                        })
                    }
                }
            }
            0x80..=0x8F => {
                let rel = self.fetch_sz(osz);
                if self.cond(op & 0xF) {
                    self.jump_rel(rel);
                }
            }
            0x90..=0x9F => {
                let m = self.modrm(p);
                let v = self.cond(op & 0xF) as u32;
                self.wr(&m, 1, v);
            }
            0xA0 | 0xA8 => {
                let v = self.cpu.sregs[if op == 0xA0 { 4 } else { 5 }] as u32;
                self.push(osz, v);
            }
            0xA1 | 0xA9 => {
                let v = self.pop(osz) as u16;
                self.cpu.sregs[if op == 0xA1 { 4 } else { 5 }] = v;
            }
            0xA2 => {
                return Err(Stop::Unsupported {
                    cs: self.cpu.cs(),
                    ip: self.start_ip,
                    what: "CPUID",
                });
            }
            0xA3 | 0xAB | 0xB3 | 0xBB | 0xBA => {
                let m = self.modrm(p);
                let bits = osz as u32 * 8;
                let (bitoff, mut mm) = if op == 0xBA {
                    (self.fetch8() as u32 % bits, m)
                } else {
                    let idx = self.cpu.reg(osz, m.reg as usize);
                    if m.mem {
                        let sidx = sext(osz, idx);
                        let word = sidx.div_euclid(bits as i64);
                        let mut mm = m;
                        mm.off = m.off.wrapping_add((word * osz as i64) as u16);
                        (sidx.rem_euclid(bits as i64) as u32, mm)
                    } else {
                        (idx % bits, m)
                    }
                };
                if op != 0xBA {
                    mm.reg = 0;
                }
                let which = if op == 0xBA {
                    if m.reg < 4 {
                        return self.invalid(h, code);
                    }
                    m.reg - 4
                } else {
                    (op >> 3) & 3
                };
                let v = self.rd(&mm, osz);
                let bit = 1u32 << bitoff;
                self.cpu.set_flag(CF, v & bit != 0);
                let nv = match which {
                    0 => None,
                    1 => Some(v | bit),
                    2 => Some(v & !bit),
                    _ => Some(v ^ bit),
                };
                if let Some(nv) = nv {
                    self.wr(&mm, osz, nv);
                }
            }
            0xA4 | 0xA5 | 0xAC | 0xAD => {
                let m = self.modrm(p);
                let count = if op & 1 == 0 { self.fetch8() } else { self.cpu.cl() } as u32 & 31;
                let bits = osz as u32 * 8;
                if count != 0 && count <= bits {
                    let dst = self.rd(&m, osz) as u64;
                    let src = self.cpu.reg(osz, m.reg as usize) as u64;
                    let msk = mask(osz) as u64;
                    let (r, cf) = if op < 0xAC {
                        let wide = (dst << bits) | src;
                        let r = (wide << count) >> bits;
                        (r & msk, (dst >> (bits - count)) & 1 != 0)
                    } else {
                        let wide = (src << bits) | dst;
                        let r = wide >> count;
                        (r & msk, (dst >> (count - 1)) & 1 != 0)
                    };
                    let r = r as u32;
                    let mut f = szp(osz, r);
                    if cf {
                        f |= CF;
                    }
                    if (r ^ dst as u32) & sign(osz) != 0 {
                        f |= OF;
                    }
                    self.setf(!ARITH, f);
                    self.wr(&m, osz, r);
                }
            }
            0xAF => {
                let m = self.modrm(p);
                let a = self.cpu.reg(osz, m.reg as usize);
                let b = self.rd(&m, osz);
                let r = self.imul3(osz, a, b);
                self.cpu.set_reg(osz, m.reg as usize, r);
            }
            0xB2 | 0xB4 | 0xB5 => {
                let s = match op {
                    0xB2 => SS,
                    0xB4 => 4,
                    _ => 5,
                };
                if self.load_far_ptr(p, osz, s).is_err() {
                    return self.invalid(h, code);
                }
            }
            0xB6 | 0xB7 | 0xBE | 0xBF => {
                let m = self.modrm(p);
                let ssz = if op & 1 == 0 { 1 } else { 2 };
                let v = self.rd(&m, ssz);
                let v = if op >= 0xBE { sext(ssz, v) as u32 } else { v };
                self.cpu.set_reg(osz, m.reg as usize, v & mask(osz));
            }
            0xBC | 0xBD => {
                let m = self.modrm(p);
                let v = self.rd(&m, osz) & mask(osz);
                if v == 0 {
                    self.cpu.flags |= ZF;
                } else {
                    self.cpu.flags &= !ZF;
                    let r = if op == 0xBC {
                        v.trailing_zeros()
                    } else {
                        31 - v.leading_zeros()
                    };
                    self.cpu.set_reg(osz, m.reg as usize, r);
                }
            }
            _ => return self.invalid(h, code),
        }
        Ok(())
    }
}
