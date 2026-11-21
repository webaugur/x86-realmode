//! Loaders: raw binary blobs, DOS `.COM` and MZ `.EXE` images, and a minimal PSP.

use crate::io::IoBus;
use crate::machine::Machine;
use crate::memory::Memory;
use core::fmt;

/// Loader errors.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LoadError {
    /// File shorter than its header claims (or than 28 bytes).
    Truncated,
    /// No `MZ`/`ZM` signature.
    NotMz,
    /// The image does not fit below the 1 MiB boundary at the requested segment.
    TooLarge,
}

impl fmt::Display for LoadError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            LoadError::Truncated => "file is truncated",
            LoadError::NotMz => "not an MZ executable",
            LoadError::TooLarge => "image does not fit in conventional memory",
        })
    }
}

#[cfg(feature = "std")]
impl std::error::Error for LoadError {}

/// Parsed MZ header fields.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MzHeader {
    /// Bytes used in the last 512-byte page (0 = full page).
    pub last_page_bytes: u16,
    /// Number of 512-byte pages in the file (including the header).
    pub pages: u16,
    /// Number of relocation entries.
    pub relocations: u16,
    /// Header size in paragraphs.
    pub header_paragraphs: u16,
    /// Minimum extra paragraphs needed after the image.
    pub min_alloc: u16,
    /// Maximum extra paragraphs requested.
    pub max_alloc: u16,
    /// Initial SS, relative to the load segment.
    pub ss: u16,
    /// Initial SP.
    pub sp: u16,
    /// Checksum (unused).
    pub checksum: u16,
    /// Initial IP.
    pub ip: u16,
    /// Initial CS, relative to the load segment.
    pub cs: u16,
    /// File offset of the relocation table.
    pub reloc_offset: u16,
    /// Overlay number.
    pub overlay: u16,
}

impl MzHeader {
    /// Parse the 28-byte header.
    pub fn parse(data: &[u8]) -> Result<MzHeader, LoadError> {
        if data.len() < 28 {
            return Err(LoadError::Truncated);
        }
        if &data[..2] != b"MZ" && &data[..2] != b"ZM" {
            return Err(LoadError::NotMz);
        }
        let w = |i: usize| u16::from_le_bytes([data[i], data[i + 1]]);
        Ok(MzHeader {
            last_page_bytes: w(2),
            pages: w(4),
            relocations: w(6),
            header_paragraphs: w(8),
            min_alloc: w(10),
            max_alloc: w(12),
            ss: w(14),
            sp: w(16),
            checksum: w(18),
            ip: w(20),
            cs: w(22),
            reloc_offset: w(24),
            overlay: w(26),
        })
    }
    /// File offset where the load image starts.
    pub fn image_start(&self) -> usize {
        self.header_paragraphs as usize * 16
    }
    /// File offset where the load image ends (anything after it is overlay data).
    pub fn image_end(&self) -> usize {
        let mut end = self.pages as usize * 512;
        if self.last_page_bytes != 0 {
            end = end.saturating_sub(512 - self.last_page_bytes as usize);
        }
        end
    }
}

/// Where a program was loaded and its initial registers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Loaded {
    /// PSP segment (DS = ES = this at entry).
    pub psp: u16,
    /// Segment the image was loaded at (PSP + 0x10).
    pub load_seg: u16,
    /// Image size in bytes.
    pub image_len: u32,
    /// Initial CS.
    pub cs: u16,
    /// Initial IP.
    pub ip: u16,
    /// Initial SS.
    pub ss: u16,
    /// Initial SP.
    pub sp: u16,
}

/// Copy a raw blob to `seg:off` (no registers are touched).
pub fn load_raw<M: Memory, I: IoBus>(m: &mut Machine<M, I>, seg: u16, off: u16, data: &[u8]) {
    let base = m.lin(seg, off);
    m.mem.load(base, data);
}

/// Build a minimal Program Segment Prefix at `psp:0000`: `INT 20h` at 0, top-of-memory
/// segment at 2, environment segment at 2Ch, `INT 21h / RETF` at 50h, blank FCBs at 5Ch/6Ch and the
/// command tail (max 126 bytes, CR-terminated) at 80h. Also points the DTA (not tracked here) at
/// 80h by convention.
pub fn build_psp<M: Memory, I: IoBus>(m: &mut Machine<M, I>, psp: u16, mem_top: u16, env_seg: u16, cmd_tail: &[u8]) {
    let mut p = [0u8; 256];
    p[0] = 0xCD;
    p[1] = 0x20;
    p[2..4].copy_from_slice(&mem_top.to_le_bytes());
    p[0x2C..0x2E].copy_from_slice(&env_seg.to_le_bytes());
    p[0x32..0x34].copy_from_slice(&20u16.to_le_bytes()); // handle table size
    p[0x34..0x36].copy_from_slice(&0x18u16.to_le_bytes()); // handle table pointer -> PSP:18
    p[0x36..0x38].copy_from_slice(&psp.to_le_bytes());
    p[0x18..0x2C].fill(0xFF);
    p[0x18..0x1D].copy_from_slice(&[1, 1, 1, 0, 2]); // stdin/out/err/aux/prn
    p[0x50] = 0xCD;
    p[0x51] = 0x21;
    p[0x52] = 0xCB;
    for f in [0x5C, 0x6C] {
        p[f + 1..f + 12].fill(b' ');
    }
    let n = cmd_tail.len().min(126);
    p[0x80] = n as u8;
    p[0x81..0x81 + n].copy_from_slice(&cmd_tail[..n]);
    p[0x81 + n] = 0x0D;
    m.write_bytes(psp, 0, &p);
}

/// Load a DOS `.COM` program: PSP at `psp:0`, code at `psp:0100`, SP = FFFE with a 0 word
/// pushed (so `RET` reaches `INT 20h`). Sets CS=DS=ES=SS=psp.
pub fn load_com<M: Memory, I: IoBus>(
    m: &mut Machine<M, I>,
    data: &[u8],
    psp: u16,
    cmd_tail: &[u8],
) -> Result<Loaded, LoadError> {
    if data.len() > 0xFF00 - 2 || m.lin(psp, 0) as usize + 0x10000 > 0x10_0000 {
        return Err(LoadError::TooLarge);
    }
    build_psp(m, psp, 0xA000, 0, cmd_tail);
    m.write_bytes(psp, 0x100, data);
    let c = &mut m.cpu;
    for s in [0, 1, 2, 3] {
        c.sregs[s] = psp;
    }
    c.ip = 0x100;
    c.set_sp(0xFFFE);
    m.write16(psp, 0xFFFE, 0);
    Ok(Loaded {
        psp,
        load_seg: psp,
        image_len: data.len() as u32,
        cs: psp,
        ip: 0x100,
        ss: psp,
        sp: 0xFFFE,
    })
}

/// Load an MZ executable with its PSP at `psp` (image at `psp + 0x10`), apply relocations and
/// set CS:IP, SS:SP, DS = ES = PSP and AX = 0, like DOS `EXEC`.
pub fn load_mz<M: Memory, I: IoBus>(
    m: &mut Machine<M, I>,
    data: &[u8],
    psp: u16,
    cmd_tail: &[u8],
) -> Result<Loaded, LoadError> {
    let h = MzHeader::parse(data)?;
    let start = h.image_start();
    let end = h.image_end().min(data.len());
    if start > end || h.image_end() > data.len() + 511 {
        return Err(LoadError::Truncated);
    }
    let image = &data[start..end];
    let load_seg = psp.wrapping_add(0x10);
    let base = (load_seg as usize) << 4;
    if base + image.len() + h.min_alloc as usize * 16 > 0xA_0000 {
        return Err(LoadError::TooLarge);
    }
    build_psp(m, psp, 0xA000, 0, cmd_tail);
    m.mem.load(base as u32, image);
    let rt = h.reloc_offset as usize;
    for i in 0..h.relocations as usize {
        let e = rt + i * 4;
        if e + 4 > data.len() {
            return Err(LoadError::Truncated);
        }
        let off = u16::from_le_bytes([data[e], data[e + 1]]);
        let seg = u16::from_le_bytes([data[e + 2], data[e + 3]]).wrapping_add(load_seg);
        let v = m.read16(seg, off).wrapping_add(load_seg);
        m.write16(seg, off, v);
    }
    let l = Loaded {
        psp,
        load_seg,
        image_len: image.len() as u32,
        cs: h.cs.wrapping_add(load_seg),
        ip: h.ip,
        ss: h.ss.wrapping_add(load_seg),
        sp: h.sp,
    };
    let c = &mut m.cpu;
    c.set_cs(l.cs);
    c.ip = l.ip;
    c.set_ss(l.ss);
    c.set_sp(l.sp);
    c.set_ds(psp);
    c.set_es(psp);
    c.set_ax(0);
    Ok(l)
}
