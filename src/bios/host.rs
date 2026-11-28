//! The host side of the BIOS: console, keys, clock, printer, serial and disks.

use super::disk::DiskBackend;
use crate::cpu::Cpu;
use alloc::boxed::Box;
use alloc::collections::VecDeque;
use alloc::vec::Vec;

/// Wall-clock time for INT 1Ah AH=02h/04h (binary, not BCD).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RtcTime {
    /// Full year, e.g. 1994.
    pub year: u16,
    /// Month 1-12.
    pub month: u8,
    /// Day 1-31.
    pub day: u8,
    /// Hour 0-23.
    pub hour: u8,
    /// Minute 0-59.
    pub minute: u8,
    /// Second 0-59.
    pub second: u8,
}

/// Everything the BIOS needs from the outside world. Every method has a default so
/// `struct H; impl BiosHost for H {}` is a valid (silent, diskless) host.
pub trait BiosHost {
    /// A character reached the console (INT 10h teletype / write string). Text is also written
    /// into video RAM at `B800:0000`, so a host can render from either.
    fn put_char(&mut self, _c: u8) {}
    /// A key is available from the host keyboard: `(scan code, ASCII)`. Polled by INT 09h and
    /// by INT 16h when the BDA buffer is empty. Default none.
    fn poll_key(&mut self) -> Option<(u8, u8)> {
        None
    }
    /// Real-time clock for INT 1Ah AH=02h/04h. `None` (default) makes them fail with CF=1, like
    /// a PC/XT without an RTC.
    fn rtc(&mut self) -> Option<RtcTime> {
        None
    }
    /// Tick count since midnight at 18.2065 Hz used to initialise the BDA counter at install.
    fn ticks_now(&mut self) -> u32 {
        0
    }
    /// INT 15h AH=86h wait of `us` microseconds (AT-class services only).
    fn delay_us(&mut self, _us: u32) {}
    /// INT 17h AH=00h: print `c` on printer `port` (0-2). Returns the status byte
    /// (default `0x90` = not busy, selected).
    fn printer_write(&mut self, _port: u8, _c: u8) -> u8 {
        0x90
    }
    /// INT 17h AH=02h status for printer `port`. Default `0x90`.
    fn printer_status(&mut self, _port: u8) -> u8 {
        0x90
    }
    /// INT 17h AH=01h initialise printer `port`. Returns status (default `0x90`).
    fn printer_init(&mut self, _port: u8) -> u8 {
        0x90
    }
    /// Block device for INT 13h drive `drive` (`0x00`/`0x01` floppies, `0x80`/`0x81` hard
    /// disks). Default: no disks.
    fn disk(&mut self, _drive: u8) -> Option<&mut dyn DiskBackend> {
        None
    }
    /// INT 14h for serial port `port` (0 = COM1). Perform the function in `cpu.ah()` and return
    /// `true`; with the `uart` feature call [`crate::uart::int14`]. Returning `false` (default)
    /// reports a timeout (`AH = 80h`).
    fn serial(&mut self, _cpu: &mut Cpu, _port: u8) -> bool {
        false
    }
}

/// A ready-made host that collects output in memory, queues keys and holds disk images. Handy
/// for tests, examples and simple front ends.
#[derive(Default)]
pub struct BasicHost {
    /// Console output (INT 10h teletype).
    pub console: Vec<u8>,
    /// Keys to deliver: `(scan, ascii)`.
    pub keys: VecDeque<(u8, u8)>,
    /// Bytes printed on LPT1..LPT3.
    pub printer: [Vec<u8>; 3],
    /// Clock returned by INT 1Ah AH=02h/04h (`None` = no RTC).
    pub rtc: Option<RtcTime>,
    /// Initial BDA tick count.
    pub ticks: u32,
    /// Disks by INT 13h drive number.
    pub disks: Vec<(u8, Box<dyn DiskBackend>)>,
}

impl BasicHost {
    /// New empty host.
    pub fn new() -> Self {
        Self::default()
    }
    /// Attach (or replace) the disk for `drive`.
    pub fn attach_disk(&mut self, drive: u8, disk: impl DiskBackend + 'static) {
        self.disks.retain(|d| d.0 != drive);
        self.disks.push((drive, Box::new(disk)));
    }
    /// Queue an ASCII key with scan code 0.
    pub fn type_str(&mut self, s: &str) {
        for b in s.bytes() {
            self.keys.push_back((0, b));
        }
    }
}

impl BiosHost for BasicHost {
    fn put_char(&mut self, c: u8) {
        self.console.push(c);
    }
    fn poll_key(&mut self) -> Option<(u8, u8)> {
        self.keys.pop_front()
    }
    fn rtc(&mut self) -> Option<RtcTime> {
        self.rtc
    }
    fn ticks_now(&mut self) -> u32 {
        self.ticks
    }
    fn printer_write(&mut self, port: u8, c: u8) -> u8 {
        if let Some(p) = self.printer.get_mut(port as usize) {
            p.push(c);
        }
        0x90
    }
    fn disk(&mut self, drive: u8) -> Option<&mut dyn DiskBackend> {
        match self.disks.iter_mut().find(|d| d.0 == drive) {
            Some(d) => Some(d.1.as_mut()),
            None => None,
        }
    }
}
