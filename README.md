# x86-realmode

An embeddable, pure-Rust emulator for **16-bit real-mode x86**: 8086/8088, 80186, 80286 real
mode, plus the commonly used 80386 real-mode extensions. It runs code fragments and small
programs from DOS-era software inside a Rust host. Port I/O, interrupts and chosen code addresses
are handed to your code.

It was written to run the device algorithms of the Needham's EMP-30 programmer (x86 fragments in
`EMP30LIB.DAT`) on a Raspberry Pi 1, and it is meant to be reused for other ports, for example DOS
radio-programming tools that talk to a 16550 UART. The crate contains nothing EMP-30-specific;
EMP-30 code is used only in the tests and the example.

* `no_std` + `alloc` core with no dependencies. It builds for `arm-unknown-linux-gnueabihf`
  (ARMv6, Pi 1) and `thumbv6m-none-eabi`.
* There is no allocation per instruction. Decoding is a `match` on the opcode byte, and the
  arithmetic code is shared across 8-, 16- and 32-bit operand sizes.
* **100%** of the SingleStepTests 8088 v2 suite passes (2,927,000 documented and undocumented
  opcode tests, plus 80,000 undefined forms; see Tests).
* License: **MIT OR Apache-2.0** (`LICENSE-MIT`, `LICENSE-APACHE`).

## Quick start

```rust
use x86_realmode::{loader, CpuModel, FlatMemory, Machine, NullIo, Stop};

let mut m = Machine::new(CpuModel::I8086, FlatMemory::new(), NullIo);
// mov ax,1234h ; add ax,ax ; retf
loader::load_raw(&mut m, 0x1000, 0, &[0xB8, 0x34, 0x12, 0x01, 0xC0, 0xCB]);
m.cpu.set_ss(0x2000);
m.cpu.set_sp(0xFFFE);
assert_eq!(m.call_far(&mut (), 0x1000, 0, 1_000), Stop::Returned);
assert_eq!(m.cpu.ax(), 0x2468);
```

## API overview

| Item | Purpose |
|---|---|
| `Machine<M: Memory, I: IoBus>` | CPU (`cpu`), memory (`mem`), I/O bus (`io`), `model`, counters `instructions` / `cycles`, and options (`stop_on_null_vector`, `trace`, `far_sentinel`, `near_sentinel`, `invalid_opcode_int6`, `set_a20`). |
| `Cpu` | `regs: [u32; 8]`, `sregs: [u16; 6]` (ES CS SS DS FS GS), `ip`, `flags`; accessors `ax()/set_ax()`, `al()`, `cs()`, `cf()/set_cf()`, `reg8/reg16/reg(size,i)`, etc. |
| `CpuModel` | `I8086`, `I80186`, `I80286`, `I80386` (default). See "Model differences". |
| `Memory` trait / `FlatMemory` | Physical memory accessed by linear address (`read_u8`/`write_u8`, with optional fast word methods). `FlatMemory` is 1 MiB plus the HMA in a single allocation, and it can optionally write-protect a ROM window. |
| `IoBus` trait / `NullIo` | `in8/out8` are required. `in16/out16/in32/out32` default to consecutive byte accesses, as an 8-bit ISA card would see them. |
| `Hooks<M, I>` trait | Host callbacks, all optional: `interrupt(m, vector) -> IntAction`, `trap(m, cs, ip) -> HookAction`, `busy_wait(m, cs, ip, n) -> BusyWait`, `trace(m)`. `()` implements it with every default. |
| `m.step(&mut hooks)` | Executes one instruction, delivers one pending IRQ, or runs one native hook. Returns `Result<(), Stop>`. |
| `m.run(&mut hooks, max_instructions) -> Stop` | Runs until a stop condition or the instruction budget runs out. |
| `m.call_far / call_near(&mut hooks, cs, ip, max) -> Stop` | Pushes a sentinel return address, runs, and returns `Stop::Returned` when the procedure returns. Calls can be nested from inside hooks. After any other stop the sentinel stays armed, so `run` can resume; `abort_calls()` drops it. |
| `m.add_breakpoint / add_hook / remove_trap / clear_traps` | Address traps keyed by physical address. A breakpoint stops before the instruction, and calling `run` again continues past it. |
| `m.raise_irq(vector)` | Hardware interrupt, delivered when IF=1 (lowest vector first). It also wakes the CPU from `HLT`. |
| `m.read8/16/32`, `write8/16/32`, `read_bytes`, `write_bytes`, `push16`, `pop16`, `do_return` | Helpers for hooks, using segment:offset with 8086 in-segment wrap. |
| `loader::{load_raw, load_com, load_mz, build_psp, MzHeader}` | Loads raw blobs, `.COM` files, and MZ `.EXE` files (relocations, CS:IP/SS:SP, DS=ES=PSP), and builds a minimal PSP. |
| `Stop` | `InstructionLimit`, `Breakpoint{cs,ip}`, `Returned`, `Halted`, `Host(code)`, `InvalidOpcode{cs,ip,opcode}`, `Unsupported{cs,ip,what}`, `UnhandledInterrupt{vector,cs,ip}`. The fault-like stops leave CS:IP on the offending instruction. |

### Interrupts

`Hooks::interrupt` is called for **every** interrupt: `INT n`, `INT3`, `INTO`, divide error,
`BOUND`, single-step, and raised IRQs. It runs before the IVT is consulted.

* `IntAction::Handled`: the host has serviced the interrupt natively (typical HLE of DOS/BIOS
  calls). Nothing is pushed, and execution continues at the current CS:IP, which is the address
  after `INT n`. Set the result registers and flags such as CF directly.
* `IntAction::Chain`: the interrupt is dispatched through the IVT as on real hardware. If the
  vector is 0000:0000 and `stop_on_null_vector` is set (the default), the run stops with
  `Stop::UnhandledInterrupt` instead of jumping into nowhere.
* `IntAction::Stop(code)`: `run` returns `Stop::Host(code)`. CS:IP is the return address, so the
  run can be resumed.

For faults, the CS:IP that a hook sees is the address the CPU would push. On the 8086 model that
is the *next* instruction (8086 divide-error behaviour). On 80186 and later it is the *faulting*
instruction, so a hook that returns `Handled` for a 186+ fault must adjust IP itself.

### Native routines at code addresses

Use `m.add_hook(seg, off)` to register an address. When execution reaches it, `Hooks::trap` runs
and returns one of these:

* `HookAction::Return(Return::Near | NearPop(n) | Far | FarPop(n) | Iret | IretKeepFlags)`: the
  routine was replaced by Rust code, and the emulator performs the return.
* `HookAction::Execute`: run the original x86 code (the hook was only observing).
* `HookAction::Resume`: the hook set CS:IP itself.
* `HookAction::Stop(code)`: stop now. On resume the original code runs.

This is how calls into a program you have not loaded are replaced. The EMP-30 fragments, for
example, call the EXE's `LPT_WRITE` at ALG:1100 and `LPT_READ` at ALG:2100.

### Timing loops

A `LOOP $` (`E2 FE`) busy-wait calls `Hooks::busy_wait(m, cs, ip, iterations)` once per loop.
The default returns `BusyWait::Skip`, which sets CX=0 at once and still charges the 8086 cycles.
A host can sleep inside the hook to reproduce real-time delays, or return `BusyWait::Emulate`
(for example, to run a delay-calibration loop exactly). `m.cycles` is an **approximate** 8086
clock count from per-opcode base timings plus a memory-operand surcharge. It is meant for scaling
timing loops, not for bus-exact timing. Polling loops that are not `LOOP $` (`in al,dx / test /
jz`) run normally; pace them in your `IoBus` (see `examples/serial_bridge.rs`).

## Instruction coverage

* **8086/8088**: all opcodes, including the string instructions with REP/REPE/REPNE,
  segment-override prefixes, MUL/IMUL/DIV/IDIV with the divide-error interrupt, DAA/DAS/AAA/AAS/
  AAM/AAD, every shift and rotate (exact for any count), LOOP/LOOPZ/LOOPNZ/JCXZ, INT/INTO/IRET,
  XLAT, LDS/LES, IN/OUT, HLT, and LOCK/WAIT. The documented undocumented behaviour on the 8086
  model is covered as well: 60–6F as Jcc aliases, C0/C1/C8/C9 as RET aliases, `POP CS` (0F),
  SALC (D6), SETMO (D0–D3 /6), F6/F7 /1 TEST alias, register aliases for 8C/8E/8F/C6/C7, the
  REP-prefixed IDIV quotient negation, AAM 0 flags, and the IDIV −128 quotient limit. ESC (D8–DF)
  decodes its operand and does nothing, because there is no x87.
* **80186**: PUSHA/POPA, BOUND (INT 5), PUSH imm, IMUL r,rm,imm, INS/OUTS, ENTER/LEAVE, shift
  and rotate by immediate, 5-bit shift-count masking, and the invalid-opcode stop or INT 6.
* **80286 real mode**: as 80186, plus `PUSH SP` pushes the old value, FLAGS bits 12–15 read as 0,
  and SMSW.
* **80386 real mode** (the default model): the `66h` operand-size prefix (32-bit registers and
  operands across ALU, MOV, PUSH/POP, PUSHAD/POPAD, PUSHFD/POPFD, IRETD, MUL/DIV, shifts, string
  instructions, IN/OUT, CALL/JMP rel32, CWDE/CDQ), FS/GS with their prefixes, MOVZX/MOVSX, Jcc
  rel16/32, SETcc, BT/BTS/BTR/BTC (register and imm8 forms, including memory bit-offset
  addressing), BSF/BSR, SHLD/SHRD, IMUL r,rm, LSS/LFS/LGS, PUSH/POP FS/GS, and SMSW.
* **Not supported** (these stop with `Stop::Unsupported` or `InvalidOpcode`, never
  mis-execute): the `67h` address-size prefix (32-bit addressing, "unreal mode"), protected mode
  and system instructions (LGDT, MOV CRx, …), CPUID and later opcodes, and x87 arithmetic. The
  emulator does not model the prefetch queue or bus cycles, and it has no segment-limit faults
  (offset FFFF word accesses wrap inside the segment, as on the 8086).

### Model differences

| | 8086 | 80186 | 80286 | 80386 |
|---|---|---|---|---|
| 60–6F, C0/C1, C8/C9 | Jcc/RET aliases | new instructions | same | same |
| 0F | POP CS | invalid | 0F 01 (SMSW) only | two-byte map |
| Shift count | unmasked | & 31 | & 31 | & 31 |
| PUSH SP | new SP | new SP | old SP | old SP |
| Divide-error return IP | next instruction | faulting | faulting | faulting |
| FLAGS 12–15 | 1 | 1 | 0 | bit 15 = 0 |
| 66h / 64h / 65h | Jcc aliases | invalid | invalid | prefixes |

## Optional features

| Feature | Adds |
|---|---|
| `std` (default) | `std::error::Error` for `Stop` and `LoadError`. Turn it off for `no_std`. |
| `dos` | `dos::int21` (INT 21h 00/01/02/06/07/08/09/0B/19/25/2A/2C/30/35/4C) and `dos::bios` (INT 10h 0E/0F, INT 16h 00/01, INT 1Ah 00), backed by a small `DosHost` trait for console, keys and clock. A blocking key read with no key returns `Stop::Host(DOS_WAIT_KEY)` with IP rewound. No file system. |
| `uart` | `uart::Uart16550`, a register-level 8250/16450/16550A model (DLAB, IER/IIR/FCR with FIFO detection, LCR/MCR/LSR/MSR with delta bits, loopback, OUT2-gated `irq_pending()`). It sits on a `SerialBackend` trait (bytes, line config, DTR/RTS, BREAK, CTS/DSR/RI/DCD). It also includes `uart::int14`, BIOS INT 14h AH=00–03 on top of the model. |
| `bios` | An optional minimal PC BIOS, high-level-emulated in Rust, plus the plumbing to boot a real BIOS ROM image. See the next section. |
| `disasm` | `disasm::{disassemble, disassemble_at, trace_line}` using `iced-x86` (only with this feature). |

## The `bios` feature: a minimal Rust BIOS, and booting a real BIOS ROM

Off by default; EMP-30 and other fragment runners never need it. Two ways to use it:

**HLE mode (`BootMode::Hle`).** `Bios::install` (called by `Bios::init`) does what a POST leaves
behind:

* all 256 interrupt vectors point at 16-byte stubs in segment `F000` (`F000:E000` + 16 per
  vector). Each stub is real `IRET` code (IRQ stubs also send the PIC EOI; INT 08h chains INT 1Ch),
  and Rust services it through `add_hook` traps. Programs that hook a vector and chain to the
  old handler (`pushf`/`call far`, or `jmp far`) work, and option ROMs can replace INT 13h/19h;
* the BIOS Data Area at `0040:0000`: COM1-4 and LPT1-3 base ports from `BiosConfig`, equipment
  word, memory size, keyboard buffer pointers and ring, video mode/columns/page/cursor, tick
  counter and midnight flag, hard disk count, timeouts, and more;
* `F000:FFF0` is a far `JMP` to a `HLT` loop, the model ID is at `F000:FFFE` (`0xFE` XT by
  default), the BIOS date at `F000:FFF5`, INT 1Eh points at a diskette parameter table, and the
  `call_far` sentinel moves to `F000:F008` so it never collides with the reset vector.

Services (`BiosHost` supplies console, keys, clock, printer, serial and disks; everything has a
default):

| INT | Implemented |
|---|---|
| 08h / 1Ch | Timer tick: call `bios.tick(&mut m)` at 18.2065 Hz. Increments the BDA counter (with midnight rollover) and chains the user's INT 1Ch hook. |
| 09h / 16h | Keyboard through the BDA ring: `bios.push_key(&mut m, scan, ascii)` or `BiosHost::poll_key`. AH=00/10 block by halting the CPU on the stub (`Stop::Halted`) until a key arrives; 01/11 peek, 02/12 shift flags, 05 store key. |
| 10h | Text mode: set mode, cursor shape/position, page, scroll, read/write char and attribute, teletype (also sent to `BiosHost::put_char`), write string, get mode. Text goes to video RAM at `B800`/`B000`. |
| 11h, 12h | Equipment word, memory size. |
| 13h | Disk through the pluggable `DiskBackend` trait: AH=00, 01, 02, 03, 04, 05, 08, 0Ch/0Dh/10h/11h/14h (success), 15h, 16h; CHS limits, DMA-boundary error 09h, write protect 03h, BDA status. `ImageDisk` derives CHS geometry from the image size (160K to 2.88M floppies; other sizes are treated as hard disks with 16 heads and 63 sectors). |
| 14h | `BiosHost::serial` (with the `uart` feature, call `uart::int14` there); otherwise a timeout status (`AH=80h`). |
| 15h | AH=88h, C0h (configuration table at `F000:F120`). With `at_services` or model `0xFC`: AH=86h wait, 4Fh. Everything else returns `CF=1, AH=86h`. |
| 17h | Printer through `BiosHost` (default status `90h`: not busy, selected). |
| 18h / 19h | INT 19h loads the boot sector from `boot_order` (default A:, then C:) to `0000:7C00` and jumps there with `DL` = drive. If an option ROM hooked INT 19h, `Bios::boot_hle` goes through the IVT so the hook runs. INT 18h or no bootable disk: `Stop::Host(STOP_INT18 / STOP_NO_BOOT)`. |
| 1Ah | AH=00/01 ticks, 02/04 RTC time/date from `BiosHost::rtc` (no RTC: `CF=1`). |
| 20h | `Stop::Host(STOP_EXIT)`. |

Anything else is silently ignored (`Unhandled::Iret`, the default) or stops the run with
`Stop::Host(STOP_UNHANDLED | vector)` (`Unhandled::Stop`), which helps find the services a
program needs. A minimal run:

```rust
use x86_realmode::bios::{BasicHost, Bios, BiosConfig, ImageDisk};
use x86_realmode::{CpuModel, FlatMemory, Machine, NullIo};

let mut m = Machine::new(CpuModel::I8086, FlatMemory::new(), NullIo);
let mut host = BasicHost::new();
host.attach_disk(0x00, ImageDisk::from_file("dos.img")?);
let mut bios = Bios::new(host, BiosConfig::default());
let stop = bios.boot_hle(&mut m, 50_000_000); // init, option ROM scan, INT 19h, run
```

`Bios<H>` implements `Hooks`. If you also need your own hooks, call `bios.handle_trap(m, cs, ip)`
from your `Hooks::trap`.

**Option ROMs.** `scan_option_roms` does the standard scan: every 2 KB from `C800` to `F3FF`,
`55 AA`, length in 512-byte units, checksum, then a far call to `seg:0003` with a valid stack
(registers are saved and restored, DS = `0040`), skipping past the ROM's declared length.
`load_option_rom` validates and places an image in the first free slot, so it works the same for
HLE mode and for a real BIOS ROM, which does its own scan (GLaBIOS does; see below).

**ROM mode (`BootMode::Rom`).** `load_rom` maps a BIOS image (2 KB to 128 KB, power of two) to end
at `FFFFF` and reports its checksum, `protect_rom_flat` makes it read-only, and `reset` sets
`CS:IP = F000:FFF0` like power-on. `PcBus` is an `IoBus` with the motherboard chips a POST looks
for and a `register(lo, hi, device)` point for more (registered devices win over the built-ins):
8259 PIC, 8253 PIT (decrementing counters), 8255 PPI (XT or 5150 switch wiring, keyboard reset
and scan code latch), 8237 DMA registers, 6845 CGA and MDA, a 765 FDC command stub, and a port 80h
POST-code log. Drive the devices with `PcBus::clock(cycles)` between short `run` slices and pass
the vector it returns to `raise_irq`.

**Status with GLaBIOS 0.4.2 (8088, XT 5160 build).** `cargo run --release --features bios
--example rom_boot -- GLABIOS_0.4.2_8X.ROM` runs the whole POST: RAM size and test (640 KB OK),
video detection (CGA), PIT/PIC/PPI/DMA checks, keyboard reset, floppy controller reset and
recalibrate/seek, the option ROM scan (an option ROM at `C800` is found, initialised, and can hook
INT 19h; this is tested), and the INT 19h bootstrap, which prints "Disk Boot Fail" because no
floppy sectors can be read yet. **Missing:** FDC sector transfers via the 8237 (so no booting from
a floppy through the real ROM; use HLE mode, or give the ROM an option ROM that hooks INT 13h/19h),
speaker and PIT mode-accurate timing, serial/parallel port detection devices (no UARTs are
attached unless you register them), RTC. These are marked TODO in `bios/devices.rs`.

**The ROM image is a runtime file you supply.** GLaBIOS is GPLv3. It is **not** bundled,
vendored or downloaded by this crate, which stays MIT OR Apache-2.0; keeping the ROM an external
file keeps its license from reaching this code. The tests and examples only read a path you give
them: `rom_boot` takes the path as an argument, and `tests/rom_boot_env.rs` is skipped unless
`X86RM_BIOS_ROM` is set (`X86RM_BIOS_EXPECT` optionally names a string that must appear on the
screen).

```sh
cargo run --features bios --example bios_demo                       # HLE: COM program reads COM1 from the BDA
cargo run --release --features bios --example rom_boot -- BIOS.ROM  # real BIOS ROM POST report + screen dump
X86RM_BIOS_ROM=BIOS.ROM cargo test --release --features bios --test rom_boot_env -- --nocapture
```

The feature is `no_std` + `alloc` compatible (the `thumbv6m` build is part of `make nostd`).

### Porting a serial (radio programming) tool

DOS radio programmers usually either access the UART at `0x3F8`/`0x2F8` directly (often
toggling DTR/RTS or polling CTS/DSR) or call INT 14h. Some also use INT 10h/16h for their text
UI, and INT 1Ah or the PIT (ports 40h–43h) for timing. The pieces fit together like this:

```rust
struct Bus<B: SerialBackend> { com1: Uart16550<B> }
impl<B: SerialBackend> IoBus for Bus<B> {
    fn in8(&mut self, p: u16) -> u8 { match p { 0x3F8..=0x3FF => self.com1.read(p - 0x3F8), _ => 0xFF } }
    fn out8(&mut self, p: u16, v: u8) { if let 0x3F8..=0x3FF = p { self.com1.write(p - 0x3F8, v) } }
}
struct Bios;
impl<B: SerialBackend> Hooks<FlatMemory, Bus<B>> for Bios {
    fn interrupt(&mut self, m: &mut Machine<FlatMemory, Bus<B>>, v: u8) -> IntAction {
        if v == 0x14 && m.cpu.dx() == 0 && uart::int14(&mut m.cpu, &mut m.io.com1) {
            return IntAction::Handled;
        }
        IntAction::Chain
    }
}
// interrupt-driven guests: after each run slice
// if m.io.com1.irq_pending() { m.raise_irq(0x0C) }   // COM1 = IRQ4 = INT 0Ch
```

`examples/serial_bridge.rs` is a complete, runnable version. A guest program initialises COM1
through INT 14h, raises DTR/RTS through the MCR, polls LSR/THR to send a command, reads the reply,
and finally sends through INT 14h. The example runs against a simulated radio, or against a real
`/dev/tty*` (std only: a reader thread plus `stty`). Use the `serialport` crate in your
`SerialBackend` for full DTR/RTS/CTS/DSR control.

## Examples

```sh
cargo run --example trace_fragment --features disasm            # EMP-30 27C256 read routine, traced
cargo run --example trace_fragment --features disasm -- blob.bin 2000:0100 --near --trace 100
cargo run --example serial_bridge --features uart                # virtual 16550 + INT 14h
cargo run --example bios_demo --features bios                    # HLE BIOS demo
cargo run --release --example rom_boot --features bios -- ROM    # boot a real BIOS ROM you supply
cargo run --release --example bench                              # interpreter throughput
```

## Tests

```sh
cargo test                                  # unit + integration tests
cargo test --all-features                   # also bios, dos, uart, disasm; plus feature tests and doc tests
cargo clippy --all-targets -- -D warnings
make arm                                    # ARMv6 library build
make arm-test                               # whole test suite on ARMv6 under QEMU (cross-rs)
make sst-fetch sst                          # opt-in SingleStepTests 8088 conformance run
```

* `tests/instructions.rs`: 33 hand-assembled tests grouped by instruction class (ALU flags,
  INC/DEC, logic, shifts/rotates, MUL/DIV and divide error per model, BCD, string ops with REP
  and DF, segment overrides, control flow, INT/IRET, 186 and 386 extensions, model differences)
  plus API tests (sentinel calls, breakpoints, native hooks, busy-wait skip/emulate, A20, IRQ and
  HLT, TF, port I/O, MZ and COM loaders).
* `tests/emp30_fragment.rs`: real EMP-30 code (see below).
* `tests/bios.rs` (feature `bios`): IVT/BDA layout, INT 08h/10h/11h/12h/13h/14h/15h/16h/17h/19h/1Ah, disks, option ROM scan and placement, ROM load and reset, PIC/PIT/PPI/CGA/DMA models, a UART-backed INT 14h; `tests/rom_boot_env.rs`: optional real-ROM boot.
* `tests/dos_services.rs` (feature `dos`) and unit tests in `src/uart.rs` (feature `uart`).
* `tests/singlestep_8088.rs`: **opt-in** (`#[ignore]`). It runs the
  [SingleStepTests/8088](https://github.com/SingleStepTests/8088) v2 JSON vectors (MIT licence,
  recorded from a real AMD D8088), comparing all registers and the final RAM. Undefined flags are
  masked with the suite's per-opcode `flags-mask`. For divide-error exceptions the same mask is
  applied to the FLAGS image pushed on the stack, because that image contains the 8088's
  microcode-internal undefined flag bits. Prefetch queue and bus cycles are not compared.
  Result: **2,927,000 / 2,927,000 (100%), 315/315 opcode files**; undefined forms 80,000/80,000.
  The full run takes about 17 s on the build box.

### EMP-30 fragment test

`tools/extract_emp30_fixtures.py EMP30LIB.DAT EMP30.EXE` extracts four tiny fragments into
`tests/fixtures/emp30/`. These are copyrighted Needham's code, so they are excluded from
`cargo package`, and the test skips itself if they are missing:

* library table 3 entry 2: the 27C256 "read 256 bytes" loop at ALG:6100, called FAR. It includes
  a stray `INT 3`.
* table 5 entry 0: the address-counter step at ALG:4100.
* the EXE's own `LPT_WRITE` (0000:2007) and `LPT_READ` (0000:203B).

Two runs are checked against the same expected sequence: for each of 256 bytes,
`W(59,00) R(80) W(59,01) W(52,n+1)`, which is 1,024 register operations, with the buffer at
ES:0130 equal to the simulated chip contents.

1. **Native hooks** at ALG:1100/2100 (what the Pi app does): 4,868 instructions.
2. **Original link code emulated**. The test applies the EXE's start-up patches (port base 378h
   into `mov dx,imm16`, doubled OUTs NOPed) and drives a mock FPGA through the `IoBus`: 24,324
   instructions, 2,048 OUTs, 512 INs, 2,304 `mov cx,0Ch / loop $` delays skipped through the
   busy-wait hook. The byte-level traffic of the first iteration is also asserted.

## Performance

`examples/bench` (a mixed ALU, memory, CALL/RET, REP MOVSW and branch loop, 286 model, release
build):

* x86-64 build box: about 81 million instructions/s.
* ARMv6 binary under QEMU user-mode emulation on the same box: about 6.4 million instructions/s.
  This is **not** a Pi measurement. As a rough guess, a 700 MHz ARM1176 should land in the low
  single-digit MIPS, which is still many times faster than the original 4.77–33 MHz PCs.
  Measure on the Pi with `cargo run --release --example bench`.

## Open items

* 32-bit addressing (`67h`), unreal mode, protected mode, x87, and CPUID are not implemented.
* Without the `bios` feature there is no PIC, PIT or BDA: hosts raise IRQs themselves. With it,
  see the BIOS section for what is modelled and what is not.
* The DOS subset has no file or handle I/O (`3Dh`–`42h`), memory allocation (`48h`–`4Ah`), or
  EXEC. Those would be needed to run whole radio-programming EXEs that save codeplug files.
* 80186/286/386-specific behaviour is covered by hand-written tests only. The SingleStepTests
  80286 real-mode suite (binary MOO format) is a natural next conformance target.
* `cycles` is approximate. Prefetch-queue and wait-state effects are not modelled.
