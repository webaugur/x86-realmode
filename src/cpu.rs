//! CPU register file, flags and CPU model selection.

/// FLAGS register bits.
pub mod flags {
    /// Carry.
    pub const CF: u32 = 1 << 0;
    /// Parity (even parity of the low byte of the result).
    pub const PF: u32 = 1 << 2;
    /// Auxiliary carry (carry/borrow out of bit 3).
    pub const AF: u32 = 1 << 4;
    /// Zero.
    pub const ZF: u32 = 1 << 6;
    /// Sign.
    pub const SF: u32 = 1 << 7;
    /// Trap (single step).
    pub const TF: u32 = 1 << 8;
    /// Interrupt enable.
    pub const IF: u32 = 1 << 9;
    /// Direction.
    pub const DF: u32 = 1 << 10;
    /// Overflow.
    pub const OF: u32 = 1 << 11;
    /// The six arithmetic status flags.
    pub const ARITH: u32 = CF | PF | AF | ZF | SF | OF;
}

/// Which CPU generation to emulate. Affects only the documented differences between the
/// generations in real mode (see the README for the full list).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Default)]
pub enum CpuModel {
    /// Intel 8086/8088. Opcodes 0x60-0x6F alias 0x70-0x7F, `0F` is `POP CS`, shift counts are not
    /// masked, `PUSH SP` pushes the decremented value, divide errors push the address of the
    /// *next* instruction, FLAGS bits 12-15 read as 1.
    I8086,
    /// 80186/80188: adds PUSHA/POPA, BOUND, PUSH imm, IMUL imm, INS/OUTS, ENTER/LEAVE, shift by
    /// immediate, invalid-opcode exception (INT 6); shift counts masked to 5 bits.
    I80186,
    /// 80286 in real mode: as 80186, but `PUSH SP` pushes the old value and FLAGS bits 12-15
    /// read as 0.
    I80286,
    /// 80386+ in real mode: as 80286 plus the `66` operand-size prefix (32-bit registers and
    /// operands), the FS/GS segment registers and the common `0F xx` instructions
    /// (MOVZX/MOVSX, Jcc rel16, SETcc, BT*, BSF/BSR, SHLD/SHRD, IMUL r,rm, LFS/LGS/LSS).
    #[default]
    I80386,
}

/// Segment register index, in x86 encoding order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Seg {
    /// ES
    ES = 0,
    /// CS
    CS = 1,
    /// SS
    SS = 2,
    /// DS
    DS = 3,
    /// FS (386)
    FS = 4,
    /// GS (386)
    GS = 5,
}

/// 16-bit general register index, in x86 encoding order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Reg {
    /// AX / EAX
    AX = 0,
    /// CX / ECX
    CX = 1,
    /// DX / EDX
    DX = 2,
    /// BX / EBX
    BX = 3,
    /// SP / ESP
    SP = 4,
    /// BP / EBP
    BP = 5,
    /// SI / ESI
    SI = 6,
    /// DI / EDI
    DI = 7,
}

/// The architectural register state.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Cpu {
    /// General registers EAX, ECX, EDX, EBX, ESP, EBP, ESI, EDI (32-bit; 16-bit code uses the
    /// low halves).
    pub regs: [u32; 8],
    /// Segment registers ES, CS, SS, DS, FS, GS.
    pub sregs: [u16; 6],
    /// Instruction pointer.
    pub ip: u16,
    /// FLAGS (low 16 bits are meaningful).
    pub flags: u32,
}

impl Default for Cpu {
    fn default() -> Self {
        Cpu {
            regs: [0; 8],
            sregs: [0; 6],
            ip: 0,
            flags: 0x0002,
        }
    }
}

macro_rules! r16 {
    ($get:ident, $set:ident, $i:expr) => {
        #[doc = concat!("Read ", stringify!($get), ".")]
        #[inline]
        pub fn $get(&self) -> u16 {
            self.regs[$i] as u16
        }
        #[doc = concat!("Write ", stringify!($get), " (upper 16 bits of the 32-bit register are kept).")]
        #[inline]
        pub fn $set(&mut self, v: u16) {
            self.regs[$i] = (self.regs[$i] & 0xFFFF_0000) | v as u32;
        }
    };
}
macro_rules! r8 {
    ($get:ident, $set:ident, $i:expr) => {
        #[doc = concat!("Read ", stringify!($get), ".")]
        #[inline]
        pub fn $get(&self) -> u8 {
            self.reg8($i)
        }
        #[doc = concat!("Write ", stringify!($get), ".")]
        #[inline]
        pub fn $set(&mut self, v: u8) {
            self.set_reg8($i, v)
        }
    };
}
macro_rules! sr {
    ($get:ident, $set:ident, $i:expr) => {
        #[doc = concat!("Read ", stringify!($get), ".")]
        #[inline]
        pub fn $get(&self) -> u16 {
            self.sregs[$i]
        }
        #[doc = concat!("Write ", stringify!($get), ".")]
        #[inline]
        pub fn $set(&mut self, v: u16) {
            self.sregs[$i] = v;
        }
    };
}

impl Cpu {
    r16!(ax, set_ax, 0);
    r16!(cx, set_cx, 1);
    r16!(dx, set_dx, 2);
    r16!(bx, set_bx, 3);
    r16!(sp, set_sp, 4);
    r16!(bp, set_bp, 5);
    r16!(si, set_si, 6);
    r16!(di, set_di, 7);
    r8!(al, set_al, 0);
    r8!(cl, set_cl, 1);
    r8!(dl, set_dl, 2);
    r8!(bl, set_bl, 3);
    r8!(ah, set_ah, 4);
    r8!(ch, set_ch, 5);
    r8!(dh, set_dh, 6);
    r8!(bh, set_bh, 7);
    sr!(es, set_es, 0);
    sr!(cs, set_cs, 1);
    sr!(ss, set_ss, 2);
    sr!(ds, set_ds, 3);
    sr!(fs, set_fs, 4);
    sr!(gs, set_gs, 5);

    /// 8-bit register by encoding (0-3 = AL,CL,DL,BL; 4-7 = AH,CH,DH,BH).
    #[inline]
    pub fn reg8(&self, i: usize) -> u8 {
        if i < 4 {
            self.regs[i] as u8
        } else {
            (self.regs[i - 4] >> 8) as u8
        }
    }
    /// Write an 8-bit register by encoding.
    #[inline]
    pub fn set_reg8(&mut self, i: usize, v: u8) {
        if i < 4 {
            self.regs[i] = (self.regs[i] & !0xFF) | v as u32;
        } else {
            self.regs[i - 4] = (self.regs[i - 4] & !0xFF00) | ((v as u32) << 8);
        }
    }
    /// 16-bit register by encoding.
    #[inline]
    pub fn reg16(&self, i: usize) -> u16 {
        self.regs[i] as u16
    }
    /// Write a 16-bit register by encoding.
    #[inline]
    pub fn set_reg16(&mut self, i: usize, v: u16) {
        self.regs[i] = (self.regs[i] & 0xFFFF_0000) | v as u32;
    }
    /// Read a register of `size` bytes (1, 2 or 4) by encoding.
    #[inline]
    pub fn reg(&self, size: u8, i: usize) -> u32 {
        match size {
            1 => self.reg8(i) as u32,
            2 => self.regs[i] & 0xFFFF,
            _ => self.regs[i],
        }
    }
    /// Write a register of `size` bytes (1, 2 or 4) by encoding.
    #[inline]
    pub fn set_reg(&mut self, size: u8, i: usize, v: u32) {
        match size {
            1 => self.set_reg8(i, v as u8),
            2 => self.set_reg16(i, v as u16),
            _ => self.regs[i] = v,
        }
    }
    /// Test a flag bit (see [`flags`]).
    #[inline]
    pub fn flag(&self, f: u32) -> bool {
        self.flags & f != 0
    }
    /// Set or clear a flag bit.
    #[inline]
    pub fn set_flag(&mut self, f: u32, on: bool) {
        if on {
            self.flags |= f
        } else {
            self.flags &= !f
        }
    }
    /// Carry flag.
    #[inline]
    pub fn cf(&self) -> bool {
        self.flag(flags::CF)
    }
    /// Zero flag.
    #[inline]
    pub fn zf(&self) -> bool {
        self.flag(flags::ZF)
    }
    /// Set the carry flag (handy for DOS/BIOS service return status).
    #[inline]
    pub fn set_cf(&mut self, on: bool) {
        self.set_flag(flags::CF, on)
    }
    /// Set the zero flag.
    #[inline]
    pub fn set_zf(&mut self, on: bool) {
        self.set_flag(flags::ZF, on)
    }
}
