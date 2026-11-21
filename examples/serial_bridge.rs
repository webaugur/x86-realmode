//! Map a virtual 16550 UART at COM1 (0x3F8, IRQ4) to a serial backend and service BIOS INT 14h,
//! the way a port of a DOS radio-programming tool would.
//!
//! ```text
//! cargo run --example serial_bridge --features uart                       # simulated radio
//! cargo run --example serial_bridge --features uart -- --port /dev/ttyUSB0  # real port (Linux)
//! ```
//!
//! The guest program (hand-assembled below) initialises COM1 via INT 14h (9600 8N1), raises
//! DTR+RTS by writing the MCR directly, sends `ID?\r` by polling LSR/THR, reads the reply up to
//! CR by polling LSR/RBR, then sends `!` through INT 14h AH=01h.
//!
//! The real-port backend here only uses `std` (a reader thread plus `stty` for line settings),
//! so it cannot drive DTR/RTS or read CTS/DSR. For full modem-line control implement
//! `SerialBackend` on top of the `serialport` crate: `write_data_terminal_ready`,
//! `write_request_to_send`, `read_clear_to_send`, `read_data_set_ready`, `set_baud_rate`, …
//!
//! Interrupt-driven guests: after each `run` slice, `if bus.com1.irq_pending() { m.raise_irq(0x0C) }`
//! and ignore (or log) PIC EOI writes to port 0x20.

use std::io::{Read, Write};
use std::sync::mpsc::{channel, Receiver};
use std::time::Duration;
use x86_realmode::uart::{int14, LineConfig, ModemStatus, SerialBackend, Uart16550};
use x86_realmode::{loader, CpuModel, FlatMemory, Hooks, IntAction, IoBus, Machine, Stop};

// ---------------- backends ----------------

/// A pretend radio: answers `ID?\r` with `FT-817\r`, logs everything.
#[derive(Default)]
struct FakeRadio {
    line: Vec<u8>,
    reply: Vec<u8>,
    dtr_rts: (bool, bool),
}
impl SerialBackend for FakeRadio {
    fn write_byte(&mut self, b: u8) {
        println!("  guest -> radio: {:?}", b as char);
        self.line.push(b);
        if b == b'\r' {
            if self.line == b"ID?\r" {
                self.reply.extend_from_slice(b"FT-817\r");
            }
            self.line.clear();
        }
    }
    fn read_byte(&mut self) -> Option<u8> {
        (!self.reply.is_empty()).then(|| self.reply.remove(0))
    }
    fn configure(&mut self, c: LineConfig) {
        println!(
            "  line config: {} {}{}{}",
            c.baud, c.data_bits, c.parity as char, c.stop_bits
        );
    }
    fn set_control(&mut self, dtr: bool, rts: bool) {
        self.dtr_rts = (dtr, rts);
        println!("  DTR={dtr} RTS={rts}");
    }
    fn modem_status(&mut self) -> ModemStatus {
        // a radio cable that loops RTS back to CTS
        ModemStatus {
            cts: self.dtr_rts.1,
            dsr: true,
            ri: false,
            dcd: false,
        }
    }
}

/// A real tty using only std: a reader thread feeds a channel; `stty` applies line settings.
struct TtyPort {
    path: String,
    out: std::fs::File,
    rx: Receiver<u8>,
}
impl TtyPort {
    fn open(path: &str) -> std::io::Result<Self> {
        let out = std::fs::OpenOptions::new().read(true).write(true).open(path)?;
        let mut inp = out.try_clone()?;
        let (tx, rx) = channel();
        std::thread::spawn(move || {
            let mut b = [0u8; 64];
            while let Ok(n) = inp.read(&mut b) {
                for &x in &b[..n] {
                    if tx.send(x).is_err() {
                        return;
                    }
                }
            }
        });
        Ok(TtyPort {
            path: path.into(),
            out,
            rx,
        })
    }
}
impl SerialBackend for TtyPort {
    fn write_byte(&mut self, b: u8) {
        let _ = self.out.write_all(&[b]);
    }
    fn read_byte(&mut self) -> Option<u8> {
        // Pace guest polling loops to wall-clock time: an empty poll costs ~200 µs, so a DOS
        // timeout loop of 65535 polls lasts seconds as on a real PC instead of milliseconds.
        self.rx.recv_timeout(Duration::from_micros(200)).ok()
    }
    fn configure(&mut self, c: LineConfig) {
        if c.baud == 0 {
            return;
        }
        let parity = match c.parity {
            b'E' => vec!["parenb", "-parodd"],
            b'O' => vec!["parenb", "parodd"],
            _ => vec!["-parenb"],
        };
        let stop = if c.stop_bits == 2 { "cstopb" } else { "-cstopb" };
        let _ = std::process::Command::new("stty")
            .args([
                "-F",
                &self.path,
                &c.baud.to_string(),
                &format!("cs{}", c.data_bits),
                stop,
                "raw",
                "-echo",
            ])
            .args(parity)
            .status();
    }
}

// ---------------- the bus and the hooks ----------------

struct Bus<B: SerialBackend> {
    com1: Uart16550<B>,
}
impl<B: SerialBackend> IoBus for Bus<B> {
    fn in8(&mut self, port: u16) -> u8 {
        match port {
            0x3F8..=0x3FF => self.com1.read(port - 0x3F8),
            _ => 0xFF,
        }
    }
    fn out8(&mut self, port: u16, v: u8) {
        match port {
            0x3F8..=0x3FF => self.com1.write(port - 0x3F8, v),
            0x20 => {} // PIC EOI
            _ => {}
        }
    }
}

struct Bios;
impl<B: SerialBackend> Hooks<FlatMemory, Bus<B>> for Bios {
    fn interrupt(&mut self, m: &mut Machine<FlatMemory, Bus<B>>, v: u8) -> IntAction {
        if v == 0x14 && m.cpu.dx() == 0 && int14(&mut m.cpu, &mut m.io.com1) {
            return IntAction::Handled;
        }
        IntAction::Chain
    }
}

const PROGRAM: [u8; 0x55] = {
    let mut p = [0x90u8; 0x55];
    let code: [u8; 0x49] = [
        0xB8, 0xE3, 0x00, // 00 mov ax,00E3h      ; INT 14h init: 9600 8N1
        0x31, 0xD2, // 03 xor dx,dx              ; COM1
        0xCD, 0x14, // 05 int 14h
        0xBA, 0xFC, 0x03, // 07 mov dx,3FCh       ; MCR
        0xB0, 0x03, // 0A mov al,3               ; DTR|RTS
        0xEE, // 0C out dx,al
        0xBE, 0x50, 0x00, // 0D mov si,msg
        0xAC, // 10 next: lodsb
        0x08, 0xC0, // 11 or al,al
        0x74, 0x12, // 13 jz rx
        0x88, 0xC4, // 15 mov ah,al
        0xBA, 0xFD, 0x03, // 17 mov dx,3FDh       ; LSR
        0xEC, // 1A in al,dx
        0xA8, 0x20, // 1B test al,20h            ; THRE
        0x74, 0xFB, // 1D jz 1Ah
        0xBA, 0xF8, 0x03, // 1F mov dx,3F8h       ; THR
        0x88, 0xE0, // 22 mov al,ah
        0xEE, // 24 out dx,al
        0xEB, 0xE9, // 25 jmp next
        0xBF, 0x00, 0x01, // 27 rx: mov di,100h
        0xB9, 0xFF, 0xFF, // 2A mov cx,FFFFh      ; timeout
        0xBA, 0xFD, 0x03, // 2D poll: mov dx,3FDh
        0xEC, // 30 in al,dx
        0xA8, 0x01, // 31 test al,1              ; data ready
        0x75, 0x03, // 33 jnz got
        0xE2, 0xF6, // 35 loop poll
        0xF4, // 37 hlt                          ; timed out
        0xBA, 0xF8, 0x03, // 38 got: mov dx,3F8h
        0xEC, // 3B in al,dx
        0xAA, // 3C stosb
        0x3C, 0x0D, // 3D cmp al,0Dh
        0x75, 0xE9, // 3F jne 2Ah
        0xB8, 0x21, 0x01, // 41 mov ax,0121h      ; INT 14h send '!'
        0x31, 0xD2, // 44 xor dx,dx
        0xCD, 0x14, // 46 int 14h
        0xF4, // 48 hlt
    ];
    let mut i = 0;
    while i < code.len() {
        p[i] = code[i];
        i += 1;
    }
    let msg = *b"ID?\r\0";
    let mut j = 0;
    while j < msg.len() {
        p[0x50 + j] = msg[j];
        j += 1;
    }
    p
};

fn run<B: SerialBackend>(backend: B) {
    let bus = Bus {
        com1: Uart16550::new(backend),
    };
    let mut m = Machine::new(CpuModel::I80286, FlatMemory::new(), bus);
    loader::load_raw(&mut m, 0x1000, 0, &PROGRAM);
    for s in [0, 1, 3] {
        m.cpu.sregs[s] = 0x1000; // ES, CS, DS
    }
    m.cpu.set_ss(0x2000);
    m.cpu.set_sp(0xFFFE);
    let stop = m.run(&mut Bios, 50_000_000);
    let mut reply = [0u8; 16];
    m.read_bytes(0x1000, 0x100, &mut reply);
    let n = m.cpu.di().wrapping_sub(0x100) as usize;
    println!(
        "stop: {stop}; reply: {:?}; INT 14h status AH={:02X}; {} instructions",
        String::from_utf8_lossy(&reply[..n.min(16)]),
        m.cpu.ah(),
        m.instructions
    );
    assert_eq!(stop, Stop::Halted);
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    match args.iter().position(|a| a == "--port") {
        Some(i) => run(TtyPort::open(&args[i + 1]).expect("open serial port")),
        None => run(FakeRadio::default()),
    }
}
