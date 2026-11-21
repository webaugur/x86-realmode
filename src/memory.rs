//! Physical memory interface and the default flat RAM implementation.

use alloc::boxed::Box;
use alloc::vec;

/// Size of the real-mode address space reachable with A20 enabled (1 MiB + HMA).
pub const ADDRESS_SPACE: usize = 0x11_0000;

/// Physical memory as seen by the CPU. Addresses are linear (segment * 16 + offset), already
/// reduced by the A20 mask, so they are always `< 0x110000`.
///
/// Reads take `&mut self` so implementations can model memory-mapped devices (video RAM,
/// ROM shadows, watchpoints). Only `read_u8`/`write_u8` are required; override the word
/// methods for speed if the backing store is contiguous.
pub trait Memory {
    /// Read one byte.
    fn read_u8(&mut self, addr: u32) -> u8;
    /// Write one byte.
    fn write_u8(&mut self, addr: u32, val: u8);
    /// Read a little-endian word. `addr + 1` is guaranteed to be inside the address space.
    #[inline]
    fn read_u16(&mut self, addr: u32) -> u16 {
        self.read_u8(addr) as u16 | (self.read_u8(addr + 1) as u16) << 8
    }
    /// Write a little-endian word.
    #[inline]
    fn write_u16(&mut self, addr: u32, val: u16) {
        self.write_u8(addr, val as u8);
        self.write_u8(addr + 1, (val >> 8) as u8);
    }
    /// Copy bytes into memory (used by loaders). Default: byte by byte.
    fn load(&mut self, addr: u32, data: &[u8]) {
        for (i, b) in data.iter().enumerate() {
            self.write_u8(addr + i as u32, *b);
        }
    }
}

/// Flat RAM covering the whole real-mode address space (1 MiB + 64 KiB HMA), heap allocated
/// once. Optionally write-protects a ROM window.
pub struct FlatMemory {
    ram: Box<[u8]>,
    rom_start: u32,
    rom_end: u32,
}

impl Default for FlatMemory {
    fn default() -> Self {
        Self::new()
    }
}

impl FlatMemory {
    /// New zero-filled memory.
    pub fn new() -> Self {
        FlatMemory {
            ram: vec![0u8; ADDRESS_SPACE + 4].into_boxed_slice(),
            rom_start: 0,
            rom_end: 0,
        }
    }
    /// Make `[start, end)` read-only for the CPU (host writes via [`FlatMemory::bytes_mut`] still work).
    pub fn set_rom(&mut self, start: u32, end: u32) {
        self.rom_start = start;
        self.rom_end = end;
    }
    /// The whole backing store.
    pub fn bytes(&self) -> &[u8] {
        &self.ram[..ADDRESS_SPACE]
    }
    /// The whole backing store, mutable.
    pub fn bytes_mut(&mut self) -> &mut [u8] {
        &mut self.ram[..ADDRESS_SPACE]
    }
    #[inline]
    fn writable(&self, addr: u32) -> bool {
        addr < self.rom_start || addr >= self.rom_end
    }
}

impl Memory for FlatMemory {
    #[inline]
    fn read_u8(&mut self, addr: u32) -> u8 {
        self.ram[addr as usize]
    }
    #[inline]
    fn write_u8(&mut self, addr: u32, val: u8) {
        if self.writable(addr) {
            self.ram[addr as usize] = val;
        }
    }
    #[inline]
    fn read_u16(&mut self, addr: u32) -> u16 {
        let a = addr as usize;
        u16::from_le_bytes([self.ram[a], self.ram[a + 1]])
    }
    #[inline]
    fn write_u16(&mut self, addr: u32, val: u16) {
        if self.writable(addr) && self.writable(addr + 1) {
            let a = addr as usize;
            self.ram[a..a + 2].copy_from_slice(&val.to_le_bytes());
        } else {
            self.write_u8(addr, val as u8);
            self.write_u8(addr + 1, (val >> 8) as u8);
        }
    }
    fn load(&mut self, addr: u32, data: &[u8]) {
        let a = addr as usize;
        let end = (a + data.len()).min(ADDRESS_SPACE);
        self.ram[a..end].copy_from_slice(&data[..end - a]);
    }
}

impl<T: Memory + ?Sized> Memory for &mut T {
    fn read_u8(&mut self, addr: u32) -> u8 {
        (**self).read_u8(addr)
    }
    fn write_u8(&mut self, addr: u32, val: u8) {
        (**self).write_u8(addr, val)
    }
    fn read_u16(&mut self, addr: u32) -> u16 {
        (**self).read_u16(addr)
    }
    fn write_u16(&mut self, addr: u32, val: u16) {
        (**self).write_u16(addr, val)
    }
    fn load(&mut self, addr: u32, data: &[u8]) {
        (**self).load(addr, data)
    }
}

/// Linear address of `seg:off` (no A20 masking).
#[inline]
pub const fn linear(seg: u16, off: u16) -> u32 {
    ((seg as u32) << 4) + off as u32
}
