//! # x86-realmode
//!
//! A small, dependency-free, `no_std` + `alloc` emulator for 16-bit real-mode x86
//! (8086/80186/80286, plus the common 80386 real-mode extensions), built to run code fragments
//! and small programs from DOS-era software inside a Rust host.
//!
//! * [`Machine`] holds the [`Cpu`] registers, a [`Memory`] and an [`IoBus`].
//! * Port I/O (`IN`/`OUT`/`INS`/`OUTS`) goes to your [`IoBus`], e.g. GPIO, a serial port or a
//!   device model.
//! * [`Hooks`] lets the host intercept every interrupt (DOS/BIOS services in Rust), replace code
//!   at chosen `CS:IP` addresses with native routines ([`Machine::add_hook`]) and decide what to do
//!   with `LOOP $` busy-wait loops.
//! * [`Machine::call_far`]/[`Machine::call_near`] call an x86 procedure and return when it
//!   returns; [`Machine::run`] runs with an instruction budget; breakpoints stop execution.
//! * [`loader`] loads raw blobs, `.COM` and MZ `.EXE` files and builds a minimal PSP.
//!
//! Optional features: `std` (default; `std::error::Error` impls), `dos` (small INT 21h/BIOS
//! service subset), `bios` (a minimal Rust BIOS: IVT, BDA, INT 10h-1Ah, option ROMs, disk images,
//! plus ROM-boot plumbing and PC chip models), `uart` (8250/16550 UART model + INT 14h helper), `disasm` (trace/disassembly
//! via `iced-x86`).
//!
//! ```
//! use x86_realmode::{Machine, FlatMemory, NullIo, CpuModel, Stop};
//! let mut m = Machine::new(CpuModel::I8086, FlatMemory::new(), NullIo);
//! // mov ax,1234h ; add ax,ax ; retf
//! x86_realmode::loader::load_raw(&mut m, 0x1000, 0, &[0xB8, 0x34, 0x12, 0x01, 0xC0, 0xCB]);
//! m.cpu.set_ss(0x2000);
//! m.cpu.set_sp(0xFFFE);
//! assert_eq!(m.call_far(&mut (), 0x1000, 0, 1000), Stop::Returned);
//! assert_eq!(m.cpu.ax(), 0x2468);
//! ```
#![cfg_attr(not(feature = "std"), no_std)]
#![warn(missing_docs)]

extern crate alloc;

pub mod cpu;
mod exec;
pub mod io;
pub mod loader;
pub mod machine;
pub mod memory;

#[cfg(feature = "bios")]
pub mod bios;
#[cfg(feature = "disasm")]
pub mod disasm;
#[cfg(feature = "dos")]
pub mod dos;
#[cfg(feature = "uart")]
pub mod uart;

pub use cpu::{flags, Cpu, CpuModel, Reg, Seg};
pub use io::{IoBus, NullIo};
pub use machine::{BusyWait, HookAction, Hooks, IntAction, Machine, Return, Stop, TrapKind};
pub use memory::{linear, FlatMemory, Memory};

#[cfg(feature = "std")]
impl std::error::Error for Stop {}
