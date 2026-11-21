//! Port I/O interface (`IN`/`OUT`/`INS`/`OUTS`).

/// The I/O address space. The emulator calls these for every port access; implement it to
/// route ports to real hardware (GPIO, a serial port, …) or to device models.
///
/// Word and dword accesses default to consecutive byte accesses at `port`, `port+1`, …, which is
/// what an 8-bit ISA device sees. Override them if a device needs genuine 16-bit cycles.
///
/// A typical host matches on the port number:
///
/// ```
/// use x86_realmode::IoBus;
/// struct Lpt { data: u8, status: u8 }
/// impl IoBus for Lpt {
///     fn in8(&mut self, port: u16) -> u8 {
///         match port { 0x379 => self.status, 0x378 => self.data, _ => 0xFF }
///     }
///     fn out8(&mut self, port: u16, val: u8) {
///         if port == 0x378 { self.data = val }
///     }
/// }
/// ```
pub trait IoBus {
    /// Read a byte from `port`.
    fn in8(&mut self, port: u16) -> u8;
    /// Write a byte to `port`.
    fn out8(&mut self, port: u16, val: u8);
    /// Read a word (default: two byte reads, low first).
    fn in16(&mut self, port: u16) -> u16 {
        self.in8(port) as u16 | (self.in8(port.wrapping_add(1)) as u16) << 8
    }
    /// Write a word (default: two byte writes, low first).
    fn out16(&mut self, port: u16, val: u16) {
        self.out8(port, val as u8);
        self.out8(port.wrapping_add(1), (val >> 8) as u8);
    }
    /// Read a dword (default: two word reads).
    fn in32(&mut self, port: u16) -> u32 {
        self.in16(port) as u32 | (self.in16(port.wrapping_add(2)) as u32) << 16
    }
    /// Write a dword (default: two word writes).
    fn out32(&mut self, port: u16, val: u32) {
        self.out16(port, val as u16);
        self.out16(port.wrapping_add(2), (val >> 16) as u16);
    }
}

/// An I/O bus with nothing attached: reads return 0xFF (floating ISA bus), writes are ignored.
#[derive(Clone, Copy, Debug, Default)]
pub struct NullIo;

impl IoBus for NullIo {
    fn in8(&mut self, _port: u16) -> u8 {
        0xFF
    }
    fn out8(&mut self, _port: u16, _val: u8) {}
}

impl<T: IoBus + ?Sized> IoBus for &mut T {
    fn in8(&mut self, port: u16) -> u8 {
        (**self).in8(port)
    }
    fn out8(&mut self, port: u16, val: u8) {
        (**self).out8(port, val)
    }
    fn in16(&mut self, port: u16) -> u16 {
        (**self).in16(port)
    }
    fn out16(&mut self, port: u16, val: u16) {
        (**self).out16(port, val)
    }
}
