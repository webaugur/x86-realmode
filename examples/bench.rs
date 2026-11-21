//! Rough interpreter throughput: `cargo run --release --example bench`.
//! Runs a mixed loop (register ALU, memory read-modify-write, shifts, a call/ret, a short
//! REP MOVSW and a conditional branch) and reports millions of instructions per second.

use std::time::Instant;
use x86_realmode::{loader, CpuModel, FlatMemory, Machine, NullIo};

fn main() {
    // L: add ax,bx ; xor dx,ax ; mov [si],ax ; add [si+2],dx ; shl bx,1 ; adc bx,0 ;
    //    call F ; mov cx,4 ; rep movsw ; sub si,8 ; sub di,8 ; dec bp ; jnz L ; jmp L
    // F: inc ax ; ret
    let code = [
        0x01, 0xD8, 0x31, 0xC2, 0x89, 0x04, 0x01, 0x54, 0x02, 0xD1, 0xE3, 0x83, 0xD3, 0x00, 0xE8, 0x10, 0x00, 0xB9,
        0x04, 0x00, 0xF3, 0xA5, 0x83, 0xEE, 0x08, 0x83, 0xEF, 0x08, 0x4D, 0x75, 0xE1, 0xEB, 0xDF, 0x40, 0xC3,
    ];
    assert_eq!(code[0x21], 0x40);
    let mut m = Machine::new(CpuModel::I80286, FlatMemory::new(), NullIo);
    loader::load_raw(&mut m, 0x1000, 0, &code);
    m.cpu.set_cs(0x1000);
    m.cpu.set_ds(0x2000);
    m.cpu.set_es(0x3000);
    m.cpu.set_ss(0x4000);
    m.cpu.set_sp(0xFFFE);
    m.cpu.set_bx(1);
    let n = 50_000_000;
    let t = Instant::now();
    let s = m.run(&mut (), n);
    let dt = t.elapsed().as_secs_f64();
    println!(
        "{s}: {n} instructions in {dt:.2}s = {:.1} MIPS (approx {:.1} MHz-8086 equivalent)",
        n as f64 / dt / 1e6,
        m.cycles as f64 / dt / 1e6
    );
}
