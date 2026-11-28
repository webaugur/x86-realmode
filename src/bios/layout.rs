//! Fixed addresses used by the HLE BIOS: BIOS Data Area offsets and the layout of the small
//! stub area placed in segment `F000`.

/// BIOS Data Area segment (`0040:0000` = physical `00400`).
pub const BDA_SEG: u16 = 0x0040;

/// BIOS Data Area field offsets (relative to [`BDA_SEG`]).
pub mod bda {
    /// COM1..COM4 base I/O addresses (4 words; 0 = not present).
    pub const COM: u16 = 0x00;
    /// LPT1..LPT3 base I/O addresses (3 words).
    pub const LPT: u16 = 0x08;
    /// Extended BIOS data area segment (word).
    pub const EBDA: u16 = 0x0E;
    /// Equipment list word (INT 11h).
    pub const EQUIP: u16 = 0x10;
    /// Memory size in KB (INT 12h).
    pub const MEM_KB: u16 = 0x13;
    /// Keyboard shift flags 1 (byte).
    pub const KB_FLAGS1: u16 = 0x17;
    /// Keyboard shift flags 2 (byte).
    pub const KB_FLAGS2: u16 = 0x18;
    /// Keyboard buffer head offset (word, offset within segment 0040).
    pub const KB_HEAD: u16 = 0x1A;
    /// Keyboard buffer tail offset (word).
    pub const KB_TAIL: u16 = 0x1C;
    /// Keyboard buffer (16 words).
    pub const KB_BUF: u16 = 0x1E;
    /// Floppy recalibrate status (byte).
    pub const FD_RECAL: u16 = 0x3E;
    /// Floppy motor status (byte).
    pub const FD_MOTOR: u16 = 0x3F;
    /// Floppy motor off countdown (byte).
    pub const FD_MOTOR_COUNT: u16 = 0x40;
    /// Last diskette operation status (byte).
    pub const FD_STATUS: u16 = 0x41;
    /// Current video mode (byte).
    pub const VID_MODE: u16 = 0x49;
    /// Text columns (word).
    pub const VID_COLS: u16 = 0x4A;
    /// Video page size in bytes (word).
    pub const VID_PAGE_SIZE: u16 = 0x4C;
    /// Current page start offset (word).
    pub const VID_PAGE_OFF: u16 = 0x4E;
    /// Cursor position per page: 8 words, each `row << 8 | col`.
    pub const CURSOR: u16 = 0x50;
    /// Cursor shape: low byte = end line, high byte = start line (word).
    pub const CURSOR_SHAPE: u16 = 0x60;
    /// Active display page (byte).
    pub const VID_PAGE: u16 = 0x62;
    /// CRTC base port (word, 3D4h colour / 3B4h mono).
    pub const CRTC: u16 = 0x63;
    /// CRT mode register copy (3x8) (byte).
    pub const VID_MODE_REG: u16 = 0x65;
    /// CGA palette (3D9) copy (byte).
    pub const VID_PALETTE: u16 = 0x66;
    /// Timer tick counter since midnight (dword, 18.2065 Hz).
    pub const TICKS: u16 = 0x6C;
    /// Timer rolled-over-midnight flag (byte).
    pub const MIDNIGHT: u16 = 0x70;
    /// Ctrl-Break flag (byte).
    pub const BREAK: u16 = 0x71;
    /// Reset flag (word, 1234h = warm boot).
    pub const RESET_FLAG: u16 = 0x72;
    /// Last hard disk operation status (byte).
    pub const HD_STATUS: u16 = 0x74;
    /// Number of hard disks (byte).
    pub const HD_COUNT: u16 = 0x75;
    /// LPT1..3 timeouts (3 bytes).
    pub const LPT_TIMEOUT: u16 = 0x78;
    /// COM1..4 timeouts (4 bytes).
    pub const COM_TIMEOUT: u16 = 0x7C;
    /// Keyboard buffer start offset (word).
    pub const KB_START: u16 = 0x80;
    /// Keyboard buffer end offset (word, exclusive).
    pub const KB_END: u16 = 0x82;
    /// Text rows minus one (byte; EGA+ field, also set here).
    pub const VID_ROWS: u16 = 0x84;
}

/// Offset of the first interrupt stub in segment `F000`.
pub const STUB_BASE: u16 = 0xE000;
/// Size in bytes of one interrupt stub.
pub const STUB_STRIDE: u16 = 16;
/// `HLT; JMP $-1` loop the reset vector lands in (`F000:F000`).
pub const HALT_ADDR: u16 = 0xF000;
/// Default `call_far` return sentinel when the BIOS is installed (`F000:F008`, never executed).
pub const SENTINEL_ADDR: u16 = 0xF008;
/// Default INT 1Eh diskette parameter table (11 bytes) at `F000:F100`.
pub const DPT_ADDR: u16 = 0xF100;
/// INT 15h AH=C0h system configuration table at `F000:F120`.
pub const SYSCFG_ADDR: u16 = 0xF120;
/// Reset vector, `JMP FAR F000:F000` (5 bytes) at `F000:FFF0`.
pub const RESET_VECTOR: u16 = 0xFFF0;
/// BIOS release date string `MM/DD/YY` (8 bytes) at `F000:FFF5`.
pub const DATE_ADDR: u16 = 0xFFF5;
/// Model ID byte at `F000:FFFE` (0xFF = PC, 0xFE = XT, 0xFC = AT).
pub const MODEL_ADDR: u16 = 0xFFFE;

/// Offset of the stub for `vector`.
pub const fn stub_offset(vector: u8) -> u16 {
    STUB_BASE + vector as u16 * STUB_STRIDE
}

/// Vector for a stub offset, if `off` is the start of one.
pub const fn stub_vector(off: u16) -> Option<u8> {
    if off >= STUB_BASE && off < STUB_BASE + 256 * STUB_STRIDE && (off - STUB_BASE) % STUB_STRIDE == 0 {
        Some(((off - STUB_BASE) / STUB_STRIDE) as u8)
    } else {
        None
    }
}

/// `Stop::Host` code: `INT 20h` / DOS terminate (same value as `dos::DOS_EXIT`).
pub const STOP_EXIT: u32 = 0x4C00;
/// `Stop::Host` code: an interrupt without a service reached its stub (low byte = vector) when
/// [`crate::bios::Unhandled::Stop`] is configured. Resuming simply returns from the interrupt.
pub const STOP_UNHANDLED: u32 = 0xB105_0000;
/// `Stop::Host` code: `INT 18h` (no bootable device / ROM BASIC).
pub const STOP_INT18: u32 = 0xB105_1800;
/// `Stop::Host` code: `INT 19h` found nothing to boot from.
pub const STOP_NO_BOOT: u32 = 0xB105_1900;
