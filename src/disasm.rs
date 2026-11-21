//! Disassembly and trace formatting (feature `disasm`, uses `iced-x86`).

use crate::io::IoBus;
use crate::machine::Machine;
use crate::memory::Memory;
use alloc::string::String;
use core::fmt::Write;
use iced_x86::{Decoder, DecoderOptions, Formatter, IntelFormatter};

/// Disassemble one 16-bit instruction from `bytes` located at offset `ip`.
/// Returns the Intel-syntax text and the instruction length (0 if invalid).
pub fn disassemble(bytes: &[u8], ip: u16) -> (String, usize) {
    let mut d = Decoder::with_ip(16, bytes, ip as u64, DecoderOptions::NONE);
    let ins = d.decode();
    if ins.is_invalid() {
        return (String::from("(bad)"), 0);
    }
    let mut f = IntelFormatter::new();
    f.options_mut().set_hex_prefix("");
    f.options_mut().set_hex_suffix("h");
    f.options_mut().set_uppercase_hex(true);
    f.options_mut().set_space_after_operand_separator(true);
    let mut s = String::new();
    f.format(&ins, &mut s);
    (s, ins.len())
}

/// Disassemble the instruction at the machine's current CS:IP.
pub fn disassemble_at<M: Memory, I: IoBus>(m: &mut Machine<M, I>, cs: u16, ip: u16) -> (String, usize) {
    let mut buf = [0u8; 15];
    m.read_bytes(cs, ip, &mut buf);
    disassemble(&buf, ip)
}

/// One trace line: `CS:IP  bytes  instruction  ; registers flags`.
pub fn trace_line<M: Memory, I: IoBus>(m: &mut Machine<M, I>) -> String {
    let (cs, ip) = (m.cpu.cs(), m.cpu.ip);
    let mut buf = [0u8; 15];
    m.read_bytes(cs, ip, &mut buf);
    let (text, len) = disassemble(&buf, ip);
    let mut hex = String::new();
    for b in &buf[..len.clamp(1, 7)] {
        let _ = write!(hex, "{b:02X}");
    }
    let c = &m.cpu;
    let f = c.flags;
    let fl: String = [
        (11, 'O'),
        (10, 'D'),
        (9, 'I'),
        (7, 'S'),
        (6, 'Z'),
        (4, 'A'),
        (2, 'P'),
        (0, 'C'),
    ]
    .iter()
    .map(|&(b, ch)| if f & (1 << b) != 0 { ch } else { '-' })
    .collect();
    let mut s = String::new();
    let _ = write!(
        s,
        "{cs:04X}:{ip:04X}  {hex:<14} {text:<28} AX={:04X} BX={:04X} CX={:04X} DX={:04X} SI={:04X} DI={:04X} BP={:04X} SP={:04X} DS={:04X} ES={:04X} SS={:04X} {fl}",
        c.ax(),
        c.bx(),
        c.cx(),
        c.dx(),
        c.si(),
        c.di(),
        c.bp(),
        c.sp(),
        c.ds(),
        c.es(),
        c.ss()
    );
    s
}
