//! Optional 8250/16450/16550A UART device model and a BIOS INT 14h helper.
//!
//! DOS-era serial tools (radio programmers, modem software, …) either poke the UART registers
//! at `0x3F8`/`0x2F8` directly (often bit-banging DTR/RTS or polling CTS/DSR) or call BIOS
//! INT 14h. [`Uart16550`] models the registers and forwards bytes, line settings and modem
//! control lines to a [`SerialBackend`] that you connect to a real port, a socket, a PTY or a
//! test double. Put it inside your [`crate::IoBus`] and route its eight ports to it:
//!
//! ```
//! use x86_realmode::{IoBus, uart::{Uart16550, SerialBackend, LineConfig, ModemStatus}};
//! #[derive(Default)]
//! struct Wire { tx: Vec<u8> }
//! impl SerialBackend for Wire {
//!     fn write_byte(&mut self, b: u8) { self.tx.push(b) }
//!     fn read_byte(&mut self) -> Option<u8> { None }
//! }
//! struct Bus { com1: Uart16550<Wire> }
//! impl IoBus for Bus {
//!     fn in8(&mut self, port: u16) -> u8 {
//!         match port { 0x3F8..=0x3FF => self.com1.read(port - 0x3F8), _ => 0xFF }
//!     }
//!     fn out8(&mut self, port: u16, v: u8) {
//!         if let 0x3F8..=0x3FF = port { self.com1.write(port - 0x3F8, v) }
//!     }
//! }
//! ```
//!
//! Interrupt-driven programs: after each `run` slice (or each step) check
//! [`Uart16550::irq_pending`] and call [`crate::Machine::raise_irq`] with vector `0x0C` (COM1,
//! IRQ4) or `0x0B` (COM2, IRQ3). The PIC is not modelled; acknowledge-by-EOI writes to port 0x20
//! can be ignored by your bus.

/// Line settings programmed by the guest.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LineConfig {
    /// Baud rate = 115200 / divisor (0 if the divisor is 0).
    pub baud: u32,
    /// Data bits (5-8).
    pub data_bits: u8,
    /// Parity: `b'N'`, `b'O'`, `b'E'`, `b'M'` (mark) or `b'S'` (space).
    pub parity: u8,
    /// Stop bits: 1 or 2 (1.5 for 5-bit words is reported as 2).
    pub stop_bits: u8,
}

/// Modem status inputs (as seen at the PC's DB-9).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ModemStatus {
    /// Clear To Send.
    pub cts: bool,
    /// Data Set Ready.
    pub dsr: bool,
    /// Ring Indicator.
    pub ri: bool,
    /// Data Carrier Detect.
    pub dcd: bool,
}

/// Where the UART's traffic goes. Only `write_byte`/`read_byte` are required.
pub trait SerialBackend {
    /// Transmit one byte.
    fn write_byte(&mut self, b: u8);
    /// Receive one byte if available (must not block).
    fn read_byte(&mut self) -> Option<u8>;
    /// The guest changed baud rate / framing (reported when DLAB is cleared, only on change).
    fn configure(&mut self, _cfg: LineConfig) {}
    /// The guest changed DTR/RTS (MCR bits 0/1). Called on every MCR write.
    fn set_control(&mut self, _dtr: bool, _rts: bool) {}
    /// The guest set or cleared BREAK (LCR bit 6).
    fn set_break(&mut self, _on: bool) {}
    /// Current modem status inputs. Default: CTS, DSR and DCD asserted (a null-modem cable with
    /// handshake lines looped back), RI off.
    fn modem_status(&mut self) -> ModemStatus {
        ModemStatus {
            cts: true,
            dsr: true,
            ri: false,
            dcd: true,
        }
    }
}

const FIFO: usize = 16;

/// An 8250/16450/16550A UART. Registers are addressed by offset 0-7 from the base port.
pub struct Uart16550<B: SerialBackend> {
    /// The backend (public so the host can reach the real port).
    pub backend: B,
    rx: [u8; FIFO],
    rx_head: usize,
    rx_len: usize,
    ier: u8,
    lcr: u8,
    mcr: u8,
    lsr_err: u8,
    msr_last: u8,
    msr_delta: u8,
    scr: u8,
    dll: u8,
    dlm: u8,
    fifo_enabled: bool,
    thre_pending: bool,
    fifo_capable: bool,
    last_cfg: Option<LineConfig>,
}

impl<B: SerialBackend> Uart16550<B> {
    /// A 16550A (FIFO-capable). Divisor 12 (9600 baud), 8N1 until the guest programs it.
    pub fn new(backend: B) -> Self {
        Uart16550 {
            backend,
            rx: [0; FIFO],
            rx_head: 0,
            rx_len: 0,
            ier: 0,
            lcr: 0x03,
            mcr: 0,
            lsr_err: 0,
            msr_last: 0,
            msr_delta: 0,
            scr: 0,
            dll: 12,
            dlm: 0,
            fifo_enabled: false,
            thre_pending: false,
            fifo_capable: true,
            last_cfg: None,
        }
    }
    /// An 8250/16450 (no FIFO; IIR bits 7-6 always read 0, so FIFO detection fails as on the
    /// real chip).
    pub fn new_8250(backend: B) -> Self {
        let mut u = Self::new(backend);
        u.fifo_capable = false;
        u
    }

    /// Current line configuration.
    pub fn line_config(&self) -> LineConfig {
        let div = (self.dlm as u32) << 8 | self.dll as u32;
        let parity = match (self.lcr >> 3) & 7 {
            1 => b'O',
            3 => b'E',
            5 => b'M',
            7 => b'S',
            _ => b'N',
        };
        LineConfig {
            baud: 115_200u32.checked_div(div).unwrap_or(0),
            data_bits: 5 + (self.lcr & 3),
            parity,
            stop_bits: if self.lcr & 4 != 0 { 2 } else { 1 },
        }
    }
    /// DTR output (MCR bit 0).
    pub fn dtr(&self) -> bool {
        self.mcr & 1 != 0
    }
    /// RTS output (MCR bit 1).
    pub fn rts(&self) -> bool {
        self.mcr & 2 != 0
    }
    /// Tell the backend about new line settings, once DLAB is cleared and only if they changed
    /// (programs write LCR=80h, the divisor, then the final LCR).
    fn notify_config(&mut self) {
        if self.lcr & 0x80 == 0 {
            let c = self.line_config();
            if self.last_cfg != Some(c) {
                self.last_cfg = Some(c);
                self.backend.configure(c);
            }
        }
    }
    fn loopback(&self) -> bool {
        self.mcr & 0x10 != 0
    }

    /// Pull available bytes from the backend into the receive buffer (up to 16, or 1 without
    /// FIFO). Called automatically on RBR/LSR/IIR reads; call it from your main loop too if
    /// the program is interrupt driven.
    pub fn poll(&mut self) {
        if self.loopback() {
            return;
        }
        let cap = if self.fifo_enabled { FIFO } else { 1 };
        while self.rx_len < cap {
            match self.backend.read_byte() {
                Some(b) => self.push_rx(b),
                None => break,
            }
        }
    }
    fn push_rx(&mut self, b: u8) {
        let cap = if self.fifo_enabled { FIFO } else { 1 };
        if self.rx_len >= cap {
            self.lsr_err |= 0x02; // overrun
                                  // keep newest byte in the last slot, like the 8250 holding register
            let i = (self.rx_head + self.rx_len - 1) % FIFO;
            self.rx[i] = b;
            return;
        }
        let i = (self.rx_head + self.rx_len) % FIFO;
        self.rx[i] = b;
        self.rx_len += 1;
    }
    fn pop_rx(&mut self) -> u8 {
        if self.rx_len == 0 {
            return 0;
        }
        let b = self.rx[self.rx_head];
        self.rx_head = (self.rx_head + 1) % FIFO;
        self.rx_len -= 1;
        b
    }
    /// Inject a received byte directly (tests, or hosts that push data).
    pub fn receive(&mut self, b: u8) {
        self.push_rx(b);
    }

    fn msr_now(&mut self) -> u8 {
        let s = if self.loopback() {
            ModemStatus {
                cts: self.mcr & 2 != 0,
                dsr: self.mcr & 1 != 0,
                ri: self.mcr & 4 != 0,
                dcd: self.mcr & 8 != 0,
            }
        } else {
            self.backend.modem_status()
        };
        let v = (s.cts as u8) << 4 | (s.dsr as u8) << 5 | (s.ri as u8) << 6 | (s.dcd as u8) << 7;
        let changed = v ^ self.msr_last;
        let mut d = 0;
        if changed & 0x10 != 0 {
            d |= 1;
        }
        if changed & 0x20 != 0 {
            d |= 2;
        }
        if self.msr_last & 0x40 != 0 && v & 0x40 == 0 {
            d |= 4; // trailing edge of RI
        }
        if changed & 0x80 != 0 {
            d |= 8;
        }
        self.msr_delta |= d;
        self.msr_last = v;
        v
    }

    fn lsr(&mut self) -> u8 {
        self.poll();
        let mut v = 0x60 | self.lsr_err; // THRE | TEMT: transmit is instantaneous
        if self.rx_len > 0 {
            v |= 1;
        }
        v
    }

    fn iir(&mut self) -> u8 {
        self.poll();
        let fifo_bits = if self.fifo_enabled { 0xC0 } else { 0 };
        let id = if self.ier & 4 != 0 && self.lsr_err != 0 {
            0x06
        } else if self.ier & 1 != 0 && self.rx_len > 0 {
            0x04
        } else if self.ier & 2 != 0 && self.thre_pending {
            self.thre_pending = false; // reading IIR clears a THRE interrupt
            0x02
        } else {
            let _ = self.msr_now();
            if self.ier & 8 != 0 && self.msr_delta != 0 {
                0x00
            } else {
                0x01
            }
        };
        fifo_bits | id
    }

    /// Whether the UART is requesting an interrupt (IER-enabled condition present and OUT2,
    /// the PC's IRQ gate, set in MCR).
    pub fn irq_pending(&mut self) -> bool {
        if self.mcr & 0x08 == 0 {
            return false;
        }
        self.poll();
        (self.ier & 4 != 0 && self.lsr_err != 0)
            || (self.ier & 1 != 0 && self.rx_len > 0)
            || (self.ier & 2 != 0 && self.thre_pending)
            || (self.ier & 8 != 0 && {
                let _ = self.msr_now();
                self.msr_delta != 0
            })
    }

    /// Read register `offset` (0-7).
    pub fn read(&mut self, offset: u16) -> u8 {
        let dlab = self.lcr & 0x80 != 0;
        match offset & 7 {
            0 if dlab => self.dll,
            0 => {
                self.poll();
                self.pop_rx()
            }
            1 if dlab => self.dlm,
            1 => self.ier,
            2 => self.iir(),
            3 => self.lcr,
            4 => self.mcr,
            5 => {
                let v = self.lsr();
                self.lsr_err = 0;
                v
            }
            6 => {
                let v = self.msr_now();
                let d = self.msr_delta;
                self.msr_delta = 0;
                v | d
            }
            _ => self.scr,
        }
    }

    /// Write register `offset` (0-7).
    pub fn write(&mut self, offset: u16, v: u8) {
        let dlab = self.lcr & 0x80 != 0;
        match offset & 7 {
            0 if dlab => {
                self.dll = v;
            }
            0 => {
                if self.loopback() {
                    self.push_rx(v);
                } else {
                    self.backend.write_byte(v);
                }
                self.thre_pending = true;
            }
            1 if dlab => {
                self.dlm = v;
            }
            1 => {
                // enabling THRE interrupts while the holding register is empty fires at once
                if v & 2 != 0 && self.ier & 2 == 0 {
                    self.thre_pending = true;
                }
                self.ier = v & 0x0F;
            }
            2 => {
                if self.fifo_capable {
                    self.fifo_enabled = v & 1 != 0;
                    if v & 2 != 0 || !self.fifo_enabled {
                        self.rx_len = 0;
                        self.rx_head = 0;
                    }
                }
            }
            3 => {
                let old = self.lcr;
                self.lcr = v;
                if (old ^ v) & 0x40 != 0 {
                    self.backend.set_break(v & 0x40 != 0);
                }
                self.notify_config();
            }
            4 => {
                self.mcr = v & 0x1F;
                if !self.loopback() {
                    self.backend.set_control(v & 1 != 0, v & 2 != 0);
                }
            }
            5 | 6 => {}
            _ => self.scr = v,
        }
    }
}

/// BIOS INT 14h (serial port services) implemented on top of a [`Uart16550`]. Pick the UART
/// from `DX` (0 = COM1, …) in your hook, then call this:
///
/// * AH=00h: initialise from AL (bits 7-5 baud 110…9600, 4-3 parity, 2 stop bits, 1-0 word
///   length); returns AH = line status, AL = modem status.
/// * AH=01h: send AL; AH = line status (bit 7 clear = success).
/// * AH=02h: receive into AL; AH = line status with bit 7 set on timeout (no byte available).
/// * AH=03h: AH = line status, AL = modem status.
///
/// Returns `false` for other functions (registers untouched).
pub fn int14<B: SerialBackend>(cpu: &mut crate::Cpu, uart: &mut Uart16550<B>) -> bool {
    match cpu.ah() {
        0x00 => {
            let al = cpu.al();
            const DIV: [u16; 8] = [1047, 768, 384, 192, 96, 48, 24, 12];
            let div = DIV[(al >> 5) as usize];
            uart.write(3, 0x80);
            uart.write(0, div as u8);
            uart.write(1, (div >> 8) as u8);
            let parity = match (al >> 3) & 3 {
                1 => 0x08,
                3 => 0x18,
                _ => 0,
            };
            uart.write(3, (al & 3) | (al & 4) | parity);
            uart.write(1, 0);
            let (ls, ms) = (uart.read(5), uart.read(6));
            cpu.set_ah(ls);
            cpu.set_al(ms);
        }
        0x01 => {
            let al = cpu.al();
            uart.write(0, al);
            let ls = uart.read(5);
            cpu.set_ah(ls & 0x7F);
        }
        0x02 => {
            let ls = uart.read(5);
            if ls & 1 != 0 {
                let b = uart.read(0);
                cpu.set_al(b);
                cpu.set_ah(ls & 0x1E);
            } else {
                cpu.set_ah(0x80 | (ls & 0x1E));
            }
        }
        0x03 => {
            let (ls, ms) = (uart.read(5), uart.read(6));
            cpu.set_ah(ls);
            cpu.set_al(ms);
        }
        _ => return false,
    }
    true
}

#[cfg(test)]
mod tests {
    use super::*;
    use alloc::vec::Vec;

    #[derive(Default)]
    struct T {
        tx: Vec<u8>,
        rx: Vec<u8>,
        cfg: Option<LineConfig>,
        ctl: (bool, bool),
        cts: bool,
    }
    impl SerialBackend for T {
        fn write_byte(&mut self, b: u8) {
            self.tx.push(b)
        }
        fn read_byte(&mut self) -> Option<u8> {
            if self.rx.is_empty() {
                None
            } else {
                Some(self.rx.remove(0))
            }
        }
        fn configure(&mut self, c: LineConfig) {
            self.cfg = Some(c)
        }
        fn set_control(&mut self, d: bool, r: bool) {
            self.ctl = (d, r)
        }
        fn modem_status(&mut self) -> ModemStatus {
            ModemStatus {
                cts: self.cts,
                ..Default::default()
            }
        }
    }

    #[test]
    fn registers_and_lines() {
        let mut u = Uart16550::new(T::default());
        u.write(3, 0x80);
        u.write(0, 0x0C);
        u.write(1, 0);
        u.write(3, 0x1B); // 8E1
        assert_eq!(
            u.backend.cfg,
            Some(LineConfig {
                baud: 9600,
                data_bits: 8,
                parity: b'E',
                stop_bits: 1
            })
        );
        u.write(4, 0x03);
        assert_eq!(u.backend.ctl, (true, true));
        u.write(0, b'A');
        assert_eq!(u.backend.tx, b"A");
        assert_eq!(u.read(5) & 0x61, 0x60);
        u.backend.rx.extend_from_slice(b"OK");
        assert_eq!(u.read(5) & 1, 1);
        assert_eq!(u.read(0), b'O');
        // no FIFO: second byte arrives on next poll
        assert_eq!(u.read(0), b'K');
        assert_eq!(u.read(5) & 1, 0);
        // CTS edge sets delta-CTS once
        u.backend.cts = true;
        assert_eq!(u.read(6), 0x11);
        assert_eq!(u.read(6), 0x10);
        // FIFO detection
        u.write(2, 0x07);
        assert_eq!(u.read(2) & 0xC0, 0xC0);
        let mut old = Uart16550::new_8250(T::default());
        old.write(2, 0x07);
        assert_eq!(old.read(2) & 0xC0, 0);
    }

    #[test]
    fn loopback_and_irq() {
        let mut u = Uart16550::new(T::default());
        u.write(4, 0x10 | 0x08 | 0x01); // loop, OUT2, DTR
        assert_eq!(u.read(6) & 0x20, 0x20); // DSR follows DTR
        u.write(1, 0x01); // RX interrupt
        assert!(!u.irq_pending());
        u.write(0, 0x55);
        assert!(u.backend.tx.is_empty());
        assert!(u.irq_pending());
        assert_eq!(u.read(2) & 0x0F, 0x04);
        assert_eq!(u.read(0), 0x55);
        assert!(!u.irq_pending());
    }

    #[test]
    fn bios_int14() {
        let mut u = Uart16550::new(T::default());
        let mut c = crate::Cpu::default();
        c.set_ax(0x00E3); // init 9600 8N1
        assert!(int14(&mut c, &mut u));
        assert_eq!(
            u.line_config(),
            LineConfig {
                baud: 9600,
                data_bits: 8,
                parity: b'N',
                stop_bits: 1
            }
        );
        c.set_ax(0x0141);
        int14(&mut c, &mut u);
        assert_eq!(c.ah() & 0x80, 0);
        assert_eq!(u.backend.tx, b"A");
        c.set_ax(0x0200);
        int14(&mut c, &mut u);
        assert_eq!(c.ah() & 0x80, 0x80);
        u.backend.rx.push(b'Z');
        c.set_ax(0x0200);
        int14(&mut c, &mut u);
        assert_eq!((c.ah() & 0x80, c.al()), (0, b'Z'));
    }
}
