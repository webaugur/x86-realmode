#![cfg(feature = "bios")]
//! Tests for the optional Rust BIOS: IVT/BDA layout, services, disks, option ROMs, ROM plumbing.

use x86_realmode::bios::layout::*;
use x86_realmode::bios::*;
use x86_realmode::{loader, CpuModel, FlatMemory, IoBus, Machine, NullIo, Stop};

type M = Machine<FlatMemory, NullIo>;

fn setup(cfg: BiosConfig) -> (M, Bios<BasicHost>) {
    let mut m = Machine::new(CpuModel::I8086, FlatMemory::new(), NullIo);
    let mut b = Bios::new(BasicHost::new(), cfg);
    b.init(&mut m);
    (m, b)
}

/// Run `code` as a COM program at 0800:0100 (it must end in `INT 20h`).
fn run_com(m: &mut M, b: &mut Bios<BasicHost>, code: &[u8]) -> Stop {
    loader::load_com(m, code, 0x0800, b"").unwrap();
    m.run(b, 100_000)
}

/// Execute `INT vector` with the given registers set after the loader; returns the stop.
fn call_int(m: &mut M, b: &mut Bios<BasicHost>, vector: u8, set: impl FnOnce(&mut M)) -> Stop {
    loader::load_com(m, &[0xCD, vector, 0xCD, 0x20], 0x0800, b"").unwrap();
    set(m);
    m.run(b, 100_000)
}

#[test]
fn ivt_points_at_stubs_and_bda_is_filled() {
    let cfg = BiosConfig {
        com: [0x3F8, 0x2F8, 0x3E8, 0],
        lpt: [0x378, 0x278, 0],
        mem_kb: 512,
        floppies: 2,
        ..Default::default()
    };
    let (mut m, _b) = setup(cfg.clone());
    for v in [0u8, 0x08, 0x10, 0x13, 0x21, 0x70, 0xFF] {
        assert_eq!(m.read16(0, v as u16 * 4), stub_offset(v), "vector {v:02X} offset");
        assert_eq!(m.read16(0, v as u16 * 4 + 2), 0xF000);
    }
    assert_eq!(m.read16(0, 0x1E * 4), DPT_ADDR, "INT 1Eh -> diskette parameter table");
    // BDA
    assert_eq!(m.read16(0x40, 0x00), 0x3F8);
    assert_eq!(m.read16(0x40, 0x02), 0x2F8);
    assert_eq!(m.read16(0x40, 0x04), 0x3E8);
    assert_eq!(m.read16(0x40, 0x06), 0);
    assert_eq!(m.read16(0x40, 0x08), 0x378);
    assert_eq!(m.read16(0x40, 0x0A), 0x278);
    let eq = m.read16(0x40, 0x10);
    assert_eq!(eq, cfg.equipment_word());
    assert_eq!(eq & 1, 1, "floppy installed");
    assert_eq!((eq >> 6) & 3, 1, "two floppies");
    assert_eq!((eq >> 9) & 7, 3, "three serial ports");
    assert_eq!((eq >> 14) & 3, 2, "two printer ports");
    assert_eq!((eq >> 4) & 3, 2, "80x25 colour");
    assert_eq!(m.read16(0x40, 0x13), 512);
    assert_eq!(m.read16(0x40, 0x1A), 0x1E);
    assert_eq!(m.read16(0x40, 0x1C), 0x1E);
    assert_eq!(m.read16(0x40, 0x80), 0x1E);
    assert_eq!(m.read16(0x40, 0x82), 0x3E);
    assert_eq!(m.read8(0x40, 0x49), 3);
    assert_eq!(m.read16(0x40, 0x4A), 80);
    assert_eq!(m.read16(0x40, 0x63), 0x3D4);
    assert_eq!(m.read32(0x40, 0x6C), 0);
    // physical addresses of the documented fields
    assert_eq!(m.mem_read(0x400), 0xF8);
    assert_eq!(m.mem_read(0x401), 0x03);
    // F000 area
    assert_eq!(m.read8(0xF000, MODEL_ADDR), 0xFE);
    let mut date = [0u8; 8];
    m.read_bytes(0xF000, DATE_ADDR, &mut date);
    assert_eq!(&date, b"01/01/92");
    let mut rv = [0u8; 5];
    m.read_bytes(0xF000, RESET_VECTOR, &mut rv);
    assert_eq!(rv[0], 0xEA, "reset vector is a far JMP");
    assert_eq!(u16::from_le_bytes([rv[1], rv[2]]), HALT_ADDR);
    assert_eq!(u16::from_le_bytes([rv[3], rv[4]]), 0xF000);
    assert_eq!(m.read8(0xF000, HALT_ADDR), 0xF4);
    // physical stub placement
    assert_eq!(m.mem_read(0xF0000 + STUB_BASE as u32), 0xCF);
    // call_far sentinel moved away from the reset vector
    assert_eq!(m.far_sentinel, (0xF000, SENTINEL_ADDR));
    assert_ne!(m.far_sentinel.1, RESET_VECTOR);
}

trait MemRead {
    fn mem_read(&mut self, addr: u32) -> u8;
}
impl MemRead for M {
    fn mem_read(&mut self, addr: u32) -> u8 {
        use x86_realmode::Memory;
        self.mem.read_u8(addr)
    }
}

#[test]
fn model_id_and_date_are_configurable() {
    let cfg = BiosConfig {
        model_id: 0xFF,
        date: *b"04/24/81",
        far_sentinel: None,
        ..Default::default()
    };
    let (mut m, _b) = setup(cfg);
    assert_eq!(m.read8(0xF000, MODEL_ADDR), 0xFF);
    assert_eq!(m.far_sentinel, (0xF000, 0xFFF0), "far_sentinel untouched when None");
    assert_eq!(m.read8(0xF000, DATE_ADDR + 6), b'8');
}

#[test]
fn int11_and_int12() {
    let (mut m, mut b) = setup(BiosConfig::default());
    // int 11h ; mov [200h],ax ; int 12h ; mov [202h],ax ; int 20h
    let code = [0xCD, 0x11, 0xA3, 0x00, 0x02, 0xCD, 0x12, 0xA3, 0x02, 0x02, 0xCD, 0x20];
    assert_eq!(run_com(&mut m, &mut b, &code), Stop::Host(STOP_EXIT));
    assert_eq!(m.read16(0x0800, 0x200), b.cfg.equipment_word());
    assert_eq!(m.read16(0x0800, 0x202), 640);
}

#[test]
fn int16_reads_the_bda_buffer_and_blocks_until_a_key_arrives() {
    let (mut m, mut b) = setup(BiosConfig::default());
    // mov ah,0 ; int 16h ; int 20h
    let code = [0xB4, 0x00, 0xCD, 0x16, 0xCD, 0x20];
    assert!(b.push_key(&mut m, 0x1E, b'a'));
    assert_eq!(run_com(&mut m, &mut b, &code), Stop::Host(STOP_EXIT));
    assert_eq!(m.cpu.ax(), 0x1E61);
    assert_eq!(m.read16(0x40, 0x1A), m.read16(0x40, 0x1C), "buffer empty again");

    // no key: the CPU waits (HLT on the stub); a key injected later wakes it
    let mut m2 = Machine::new(CpuModel::I8086, FlatMemory::new(), NullIo);
    let mut b2 = Bios::new(BasicHost::new(), BiosConfig::default());
    b2.init(&mut m2);
    assert_eq!(run_com(&mut m2, &mut b2, &code), Stop::Halted);
    b2.push_key(&mut m2, 0x1C, b'\r');
    assert_eq!(m2.run(&mut b2, 10_000), Stop::Host(STOP_EXIT));
    assert_eq!(m2.cpu.ax(), 0x1C0D);
}

#[test]
fn int16_peek_flags_and_host_keys() {
    let (mut m, mut b) = setup(BiosConfig::default());
    // mov ah,1 ; int 16h ; int 20h  -> ZF set when empty
    let peek = [0xB4, 0x01, 0xCD, 0x16, 0xCD, 0x20];
    run_com(&mut m, &mut b, &peek);
    assert!(m.cpu.zf());
    b.host.keys.push_back((0x30, b'b'));
    run_com(&mut m, &mut b, &peek);
    assert!(!m.cpu.zf());
    assert_eq!(m.cpu.ax(), 0x3062);
    // peek did not consume it
    run_com(&mut m, &mut b, &[0xB4, 0x00, 0xCD, 0x16, 0xCD, 0x20]);
    assert_eq!(m.cpu.ax(), 0x3062);
    // INT 16h AH=05h stores a key
    call_int(&mut m, &mut b, 0x16, |m| {
        m.cpu.set_ax(0x0500);
        m.cpu.set_cx(0x2345);
    });
    assert_eq!(m.cpu.al(), 0);
    run_com(&mut m, &mut b, &[0xB4, 0x00, 0xCD, 0x16, 0xCD, 0x20]);
    assert_eq!(m.cpu.ax(), 0x2345);
}

#[test]
fn keyboard_buffer_wraps_and_reports_full() {
    let (mut m, mut b) = setup(BiosConfig::default());
    for i in 0..15u8 {
        assert!(b.push_key(&mut m, 0, b'A' + i), "key {i}");
    }
    assert!(!b.push_key(&mut m, 0, b'!'), "16-word ring holds 15 keys");
    for i in 0..15u8 {
        run_com(&mut m, &mut b, &[0xB4, 0x00, 0xCD, 0x16, 0xCD, 0x20]);
        assert_eq!(m.cpu.al(), b'A' + i);
    }
    assert!(b.push_key(&mut m, 0, b'Z'), "wrapped slot reusable");
}

#[test]
fn timer_tick_int08_updates_bda_and_chains_int1c() {
    let (mut m, mut b) = setup(BiosConfig::default());
    // user INT 1Ch handler at 0900:0000: inc word cs:[0010h] ; iret
    m.write_bytes(0x0900, 0, &[0x2E, 0xFF, 0x06, 0x10, 0x00, 0xCF]);
    m.write16(0, 0x1C * 4, 0);
    m.write16(0, 0x1C * 4 + 2, 0x0900);
    b.tick(&mut m);
    b.tick(&mut m); // coalesces: one pending request
                    // sti ; nop ; nop ; mov ah,0 ; int 1Ah ; int 20h
    let code = [0xFB, 0x90, 0x90, 0xB4, 0x00, 0xCD, 0x1A, 0xCD, 0x20];
    assert_eq!(run_com(&mut m, &mut b, &code), Stop::Host(STOP_EXIT));
    assert_eq!((m.cpu.cx(), m.cpu.dx()), (0, 1));
    assert_eq!(m.read16(0x0900, 0x10), 1, "INT 1Ch user hook ran");
    // later ticks accumulate
    for _ in 0..3 {
        b.tick(&mut m);
        run_com(&mut m, &mut b, &code);
    }
    assert_eq!(m.cpu.dx(), 4);
}

#[test]
fn tick_counter_midnight_rollover() {
    let (mut m, mut b) = setup(BiosConfig::default());
    m.write32(0x40, 0x6C, 0x0018_00AF);
    b.tick(&mut m);
    run_com(&mut m, &mut b, &[0xFB, 0x90, 0x90, 0xB4, 0x00, 0xCD, 0x1A, 0xCD, 0x20]);
    assert_eq!((m.cpu.cx(), m.cpu.dx()), (0, 0));
    assert_eq!(m.cpu.al(), 1, "midnight flag returned once");
    call_int(&mut m, &mut b, 0x1A, |m| m.cpu.set_ax(0));
    assert_eq!(m.cpu.al(), 0);
}

#[test]
fn int1a_set_ticks_and_rtc() {
    let (mut m, mut b) = setup(BiosConfig::default());
    call_int(&mut m, &mut b, 0x1A, |m| {
        m.cpu.set_ax(0x0100);
        m.cpu.set_cx(0x0012);
        m.cpu.set_dx(0x3456);
    });
    assert_eq!(m.read32(0x40, 0x6C), 0x0012_3456);
    // no RTC: CF set
    call_int(&mut m, &mut b, 0x1A, |m| m.cpu.set_ax(0x0200));
    assert!(m.cpu.cf());
    b.host.rtc = Some(RtcTime {
        year: 1994,
        month: 12,
        day: 25,
        hour: 13,
        minute: 45,
        second: 59,
    });
    call_int(&mut m, &mut b, 0x1A, |m| m.cpu.set_ax(0x0200));
    assert!(!m.cpu.cf());
    assert_eq!((m.cpu.ch(), m.cpu.cl(), m.cpu.dh()), (0x13, 0x45, 0x59));
    call_int(&mut m, &mut b, 0x1A, |m| m.cpu.set_ax(0x0400));
    assert_eq!(
        (m.cpu.ch(), m.cpu.cl(), m.cpu.dh(), m.cpu.dl()),
        (0x19, 0x94, 0x12, 0x25)
    );
}

#[test]
fn int10_teletype_writes_video_ram_and_scrolls() {
    let (mut m, mut b) = setup(BiosConfig::default());
    for c in *b"Hi\r\n" {
        call_int(&mut m, &mut b, 0x10, |m| m.cpu.set_ax(0x0E00 | c as u16));
    }
    assert_eq!(m.read16(0xB800, 0), 0x0748);
    assert_eq!(m.read16(0xB800, 2), 0x0769);
    assert_eq!(m.read16(0x40, 0x50), 0x0100, "cursor at row 1, col 0");
    assert_eq!(b.host.console, b"Hi\r\n");
    // get mode
    call_int(&mut m, &mut b, 0x10, |m| m.cpu.set_ax(0x0F00));
    assert_eq!((m.cpu.al(), m.cpu.ah(), m.cpu.bh()), (3, 80, 0));
    // fill the screen: 25 line feeds scroll row 0 off
    for _ in 0..25 {
        call_int(&mut m, &mut b, 0x10, |m| m.cpu.set_ax(0x0E0A));
    }
    assert_eq!(m.read16(0xB800, 0), 0x0720, "first line scrolled away");
    assert_eq!(m.read16(0x40, 0x50) >> 8, 24, "cursor pinned on the last row");
    // set cursor / get cursor
    call_int(&mut m, &mut b, 0x10, |m| {
        m.cpu.set_ax(0x0200);
        m.cpu.set_bx(0);
        m.cpu.set_dx(0x0510);
    });
    call_int(&mut m, &mut b, 0x10, |m| {
        m.cpu.set_ax(0x0300);
        m.cpu.set_bx(0);
    });
    assert_eq!(m.cpu.dx(), 0x0510);
}

#[test]
fn int10_write_char_attr_scroll_and_string() {
    let (mut m, mut b) = setup(BiosConfig::default());
    // AH=09: 3 x 'X' attr 0x1F at the cursor
    call_int(&mut m, &mut b, 0x10, |m| {
        m.cpu.set_ax(0x0958);
        m.cpu.set_bx(0x001F);
        m.cpu.set_cx(3);
    });
    assert_eq!(m.read16(0xB800, 4), 0x1F58);
    // AH=08 reads it back
    call_int(&mut m, &mut b, 0x10, |m| {
        m.cpu.set_ax(0x0800);
        m.cpu.set_bx(0);
    });
    assert_eq!(m.cpu.ax(), 0x1F58);
    // AH=13h write string (mode 1: update cursor) "OK" at row 2 col 4, attr 0x70
    m.write_bytes(0x0800, 0x300, b"OK");
    call_int(&mut m, &mut b, 0x10, |m| {
        m.cpu.set_ax(0x1301);
        m.cpu.set_bx(0x0070);
        m.cpu.set_cx(2);
        m.cpu.set_dx(0x0204);
        m.cpu.set_es(0x0800);
        m.cpu.set_bp(0x300);
    });
    assert_eq!(m.read16(0xB800, (2 * 80 + 4) * 2), 0x704F);
    assert_eq!(m.read16(0xB800, (2 * 80 + 5) * 2), 0x704B);
    assert_eq!(m.read16(0x40, 0x50), 0x0206);
    // AH=06 clear window rows 2..2 with attr 0x07
    call_int(&mut m, &mut b, 0x10, |m| {
        m.cpu.set_ax(0x0600);
        m.cpu.set_bx(0x0700);
        m.cpu.set_cx(0x0200);
        m.cpu.set_dx(0x024F);
    });
    assert_eq!(m.read16(0xB800, (2 * 80 + 4) * 2), 0x0720);
}

#[test]
fn int14_without_host_serial_times_out_and_int15_17_defaults() {
    let (mut m, mut b) = setup(BiosConfig::default());
    call_int(&mut m, &mut b, 0x14, |m| m.cpu.set_ax(0x0300));
    assert_eq!(m.cpu.ah(), 0x80);
    call_int(&mut m, &mut b, 0x15, |m| m.cpu.set_ax(0x8600));
    assert!(m.cpu.cf());
    assert_eq!(m.cpu.ah(), 0x86, "XT: unsupported");
    call_int(&mut m, &mut b, 0x15, |m| m.cpu.set_ax(0x8800));
    assert!(!m.cpu.cf());
    assert_eq!(m.cpu.ax(), 0);
    call_int(&mut m, &mut b, 0x15, |m| m.cpu.set_ax(0xC000));
    assert!(!m.cpu.cf());
    assert_eq!((m.cpu.es(), m.cpu.bx()), (0xF000, SYSCFG_ADDR));
    assert_eq!(m.read16(0xF000, SYSCFG_ADDR), 8);
    assert_eq!(m.read8(0xF000, SYSCFG_ADDR + 2), 0xFE);
    // printer: status 90h, print goes to the host
    call_int(&mut m, &mut b, 0x17, |m| m.cpu.set_ax(0x0200));
    assert_eq!(m.cpu.ah(), 0x90);
    call_int(&mut m, &mut b, 0x17, |m| {
        m.cpu.set_ax(0x0041);
        m.cpu.set_dx(0);
    });
    assert_eq!(m.cpu.ah(), 0x90);
    assert_eq!(b.host.printer[0], b"A");
    // missing printer port
    call_int(&mut m, &mut b, 0x17, |m| {
        m.cpu.set_ax(0x0041);
        m.cpu.set_dx(2);
    });
    assert_eq!(m.cpu.ah(), 0x01);
}

#[test]
fn at_class_int15() {
    let cfg = BiosConfig {
        model_id: 0xFC,
        ext_kb: 3072,
        ..Default::default()
    };
    let (mut m, mut b) = setup(cfg);
    call_int(&mut m, &mut b, 0x15, |m| {
        m.cpu.set_ax(0x8600);
        m.cpu.set_cx(0);
        m.cpu.set_dx(1000);
    });
    assert!(!m.cpu.cf());
    call_int(&mut m, &mut b, 0x15, |m| m.cpu.set_ax(0x8800));
    assert_eq!(m.cpu.ax(), 3072);
}

#[test]
fn unhandled_policy_iret_or_stop() {
    let (mut m, mut b) = setup(BiosConfig::default());
    // int 21h with no DOS: silent IRET
    let code = [0xB8, 0x34, 0x12, 0xCD, 0x21, 0xCD, 0x20];
    assert_eq!(run_com(&mut m, &mut b, &code), Stop::Host(STOP_EXIT));
    assert_eq!(m.cpu.ax(), 0x1234);
    b.cfg.unhandled = Unhandled::Stop;
    assert_eq!(run_com(&mut m, &mut b, &code), Stop::Host(STOP_UNHANDLED | 0x21));
    // resuming returns from the interrupt and finishes the program
    assert_eq!(m.run(&mut b, 1000), Stop::Host(STOP_EXIT));
}

#[test]
fn programs_can_hook_and_chain_to_bios_vectors() {
    let (mut m, mut b) = setup(BiosConfig::default());
    // handler at 0900:0000 for INT 12h: pushf ; call far [cs:0010] ; dec ax ; iret
    m.write_bytes(0x0900, 0, &[0x9C, 0x2E, 0xFF, 0x1E, 0x10, 0x00, 0x48, 0xCF]);
    let old_off = m.read16(0, 0x12 * 4);
    let old_seg = m.read16(0, 0x12 * 4 + 2);
    m.write16(0x0900, 0x10, old_off);
    m.write16(0x0900, 0x12, old_seg);
    m.write16(0, 0x12 * 4, 0);
    m.write16(0, 0x12 * 4 + 2, 0x0900);
    assert_eq!(
        run_com(&mut m, &mut b, &[0xCD, 0x12, 0xCD, 0x20]),
        Stop::Host(STOP_EXIT)
    );
    assert_eq!(m.cpu.ax(), 639, "BIOS answered through the chained hook");
}

// ------------------------------------------------------------------ disks / INT 13h / INT 19h

fn floppy(fill: impl Fn(usize) -> u8) -> ImageDisk {
    let data: Vec<u8> = (0..1_474_560).map(fill).collect();
    ImageDisk::new(data).unwrap()
}

#[test]
fn geometry_from_image_size() {
    let g = |n| Geometry::from_image_size(n);
    assert_eq!(
        g(368_640),
        Geometry {
            cylinders: 40,
            heads: 2,
            sectors: 9
        }
    );
    assert_eq!(
        g(737_280),
        Geometry {
            cylinders: 80,
            heads: 2,
            sectors: 9
        }
    );
    assert_eq!(
        g(1_228_800),
        Geometry {
            cylinders: 80,
            heads: 2,
            sectors: 15
        }
    );
    assert_eq!(
        g(1_474_560),
        Geometry {
            cylinders: 80,
            heads: 2,
            sectors: 18
        }
    );
    assert_eq!(
        g(2_949_120),
        Geometry {
            cylinders: 80,
            heads: 2,
            sectors: 36
        }
    );
    assert_eq!(g(1_474_560).floppy_type(), 4);
    assert_eq!(g(368_640).floppy_type(), 1);
    assert_eq!(g(737_280).floppy_type(), 3);
    assert_eq!(g(1_228_800).floppy_type(), 2);
    let hd = g(20 * 1024 * 1024);
    assert_eq!((hd.heads, hd.sectors), (16, 63));
    assert_eq!(g(1_474_560).lba(0, 0, 1), Some(0));
    assert_eq!(g(1_474_560).lba(1, 1, 18), Some((2 + 1) * 18 + 17));
    assert_eq!(g(1_474_560).lba(0, 0, 0), None);
    assert!(ImageDisk::new(vec![0; 100]).is_none());
}

#[test]
fn int13_read_write_verify_and_params() {
    let (mut m, mut b) = setup(BiosConfig::default());
    // sector n of the image is filled with (n & 0xFF) ^ 0x5A
    b.host.attach_disk(0, floppy(|i| ((i / 512) as u8) ^ 0x5A));
    // AH=02: read 2 sectors CHS 0/1/3 (LBA = 18 + 2 = 20) to 0000:0500
    let st = call_int(&mut m, &mut b, 0x13, |m| {
        m.cpu.set_ax(0x0202);
        m.cpu.set_bx(0x0500);
        m.cpu.set_cx(0x0003);
        m.cpu.set_dx(0x0100);
        m.cpu.set_es(0);
    });
    assert_eq!(st, Stop::Host(STOP_EXIT));
    assert!(!m.cpu.cf());
    assert_eq!((m.cpu.ah(), m.cpu.al()), (0, 2));
    assert_eq!(m.read8(0, 0x500), 20 ^ 0x5A);
    assert_eq!(m.read8(0, 0x500 + 512), 21 ^ 0x5A);
    assert_eq!(m.read8(0x40, 0x41), 0, "status in BDA");
    // AH=03: write sector 0/0/1 from 0000:0600 and read it back
    m.write_bytes(0, 0x600, &[0xDE, 0xAD, 0xBE, 0xEF]);
    call_int(&mut m, &mut b, 0x13, |m| {
        m.cpu.set_ax(0x0301);
        m.cpu.set_bx(0x0600);
        m.cpu.set_cx(0x0001);
        m.cpu.set_dx(0x0000);
        m.cpu.set_es(0);
    });
    assert!(!m.cpu.cf());
    call_int(&mut m, &mut b, 0x13, |m| {
        m.cpu.set_ax(0x0201);
        m.cpu.set_bx(0x0800);
        m.cpu.set_cx(0x0001);
        m.cpu.set_dx(0x0000);
        m.cpu.set_es(0);
    });
    assert_eq!(m.read8(0, 0x800), 0xDE);
    assert_eq!(m.read8(0, 0x803), 0xEF);
    // AH=04 verify
    call_int(&mut m, &mut b, 0x13, |m| {
        m.cpu.set_ax(0x0401);
        m.cpu.set_cx(0x0001);
        m.cpu.set_dx(0);
    });
    assert!(!m.cpu.cf());
    // AH=08 parameters
    call_int(&mut m, &mut b, 0x13, |m| {
        m.cpu.set_ax(0x0800);
        m.cpu.set_dx(0);
    });
    assert!(!m.cpu.cf());
    assert_eq!(m.cpu.bl(), 4, "1.44 MB drive type");
    assert_eq!(m.cpu.ch(), 79);
    assert_eq!(m.cpu.cl() & 0x3F, 18);
    assert_eq!(m.cpu.dh(), 1);
    assert_eq!(m.cpu.dl(), 1);
    assert_eq!((m.cpu.es(), m.cpu.di()), (0xF000, DPT_ADDR));
    // AH=15 disk type, AH=16 change line, AH=00 reset
    call_int(&mut m, &mut b, 0x13, |m| {
        m.cpu.set_ax(0x1500);
        m.cpu.set_dx(0);
    });
    assert_eq!((m.cpu.ah(), m.cpu.cf()), (1, false));
    call_int(&mut m, &mut b, 0x13, |m| {
        m.cpu.set_ax(0x1600);
        m.cpu.set_dx(0);
    });
    assert_eq!((m.cpu.ah(), m.cpu.cf()), (0, false));
    call_int(&mut m, &mut b, 0x13, |m| {
        m.cpu.set_ax(0x0000);
        m.cpu.set_dx(0);
    });
    assert_eq!((m.cpu.ah(), m.cpu.cf()), (0, false));
}

#[test]
fn int13_errors() {
    let (mut m, mut b) = setup(BiosConfig::default());
    b.host.attach_disk(0, floppy(|_| 0).write_protected(true));
    // sector number out of range
    call_int(&mut m, &mut b, 0x13, |m| {
        m.cpu.set_ax(0x0201);
        m.cpu.set_cx(0x0013);
        m.cpu.set_dx(0);
    });
    assert!(m.cpu.cf());
    assert_eq!(m.cpu.ah(), 0x04);
    // write-protected
    call_int(&mut m, &mut b, 0x13, |m| {
        m.cpu.set_ax(0x0301);
        m.cpu.set_cx(0x0001);
        m.cpu.set_dx(0);
        m.cpu.set_bx(0x600);
        m.cpu.set_es(0);
    });
    assert_eq!((m.cpu.cf(), m.cpu.ah()), (true, 0x03));
    // AH=01 returns last status
    call_int(&mut m, &mut b, 0x13, |m| {
        m.cpu.set_ax(0x0100);
        m.cpu.set_dx(0);
    });
    assert_eq!(m.cpu.ah(), 0x03);
    // DMA boundary
    call_int(&mut m, &mut b, 0x13, |m| {
        m.cpu.set_ax(0x0201);
        m.cpu.set_bx(0xFF00);
        m.cpu.set_cx(0x0001);
        m.cpu.set_dx(0);
        m.cpu.set_es(0);
    });
    assert_eq!((m.cpu.cf(), m.cpu.ah()), (true, 0x09));
    // no such drive / bad function
    call_int(&mut m, &mut b, 0x13, |m| {
        m.cpu.set_ax(0x0201);
        m.cpu.set_dx(1);
    });
    assert_eq!((m.cpu.cf(), m.cpu.ah()), (true, 0x80));
    call_int(&mut m, &mut b, 0x13, |m| {
        m.cpu.set_ax(0x0201);
        m.cpu.set_dx(0x80);
    });
    assert!(m.cpu.cf());
    call_int(&mut m, &mut b, 0x13, |m| {
        m.cpu.set_ax(0x7700);
        m.cpu.set_dx(0);
    });
    assert_eq!((m.cpu.cf(), m.cpu.ah()), (true, 0x01));
}

fn boot_sector(code: &[u8]) -> Vec<u8> {
    let mut s = vec![0u8; 512];
    s[..code.len()].copy_from_slice(code);
    s[510] = 0x55;
    s[511] = 0xAA;
    s
}

fn floppy_with_boot(code: &[u8]) -> ImageDisk {
    let mut data = vec![0u8; 1_474_560];
    data[..512].copy_from_slice(&boot_sector(code));
    ImageDisk::new(data).unwrap()
}

#[test]
fn int19_boots_floppy_a() {
    let mut m = Machine::new(CpuModel::I8086, FlatMemory::new(), NullIo);
    let mut b = Bios::new(BasicHost::new(), BiosConfig::default());
    // mov ax,0BEEFh ; int 20h
    b.host.attach_disk(0, floppy_with_boot(&[0xB8, 0xEF, 0xBE, 0xCD, 0x20]));
    assert_eq!(b.boot_hle(&mut m, 100_000), Stop::Host(STOP_EXIT));
    assert_eq!(m.cpu.ax(), 0xBEEF);
    assert_eq!(m.read16(0, 0x7C00), 0xEFB8, "boot sector at 0000:7C00");
    assert_eq!(m.read8(0, 0x7DFE), 0x55);
}

#[test]
fn int19_boot_registers() {
    let mut m = Machine::new(CpuModel::I8086, FlatMemory::new(), NullIo);
    let mut b = Bios::new(BasicHost::new(), BiosConfig::default());
    // mov [0500h],dl ; mov [0501h],cs ; mov [0503h],sp ; hlt
    b.host.attach_disk(
        0,
        floppy_with_boot(&[
            0x88, 0x16, 0x00, 0x05, 0x8C, 0x0E, 0x01, 0x05, 0x89, 0x26, 0x03, 0x05, 0xF4,
        ]),
    );
    assert_eq!(b.boot_hle(&mut m, 100_000), Stop::Halted);
    assert_eq!(m.read8(0, 0x500), 0);
    assert_eq!(m.read16(0, 0x501), 0);
    assert_eq!(m.read16(0, 0x503), 0x7C00);
}

#[test]
fn int19_without_bootable_media_stops() {
    let mut m = Machine::new(CpuModel::I8086, FlatMemory::new(), NullIo);
    let mut b = Bios::new(BasicHost::new(), BiosConfig::default());
    assert_eq!(b.boot_hle(&mut m, 10_000), Stop::Host(STOP_NO_BOOT));
    // unbootable (no 55AA)
    b.host.attach_disk(0, floppy(|_| 0));
    assert_eq!(b.boot_hle(&mut m, 10_000), Stop::Host(STOP_NO_BOOT));
    // hard disk fallback
    let mut hd = vec![0u8; 4 * 1024 * 1024];
    hd[..512].copy_from_slice(&boot_sector(&[0xB8, 0x02, 0x80, 0xCD, 0x20]));
    b.host.attach_disk(0x80, ImageDisk::new(hd).unwrap());
    assert_eq!(b.boot_hle(&mut m, 10_000), Stop::Host(STOP_EXIT));
    assert_eq!(m.cpu.ax(), 0x8002);
    assert_eq!(m.cpu.dl(), 0x80);
}

// ------------------------------------------------------------------ option ROMs

/// Option ROM whose init routine hooks INT 19h with a handler that loads AX=0DEADh and exits.
fn option_rom_hooking_int19() -> Vec<u8> {
    let mut rom = vec![0u8; 512];
    rom[0] = 0x55;
    rom[1] = 0xAA;
    rom[2] = 1;
    let init: &[u8] = &[
        0x31, 0xC0, // xor ax,ax
        0x8E, 0xD8, // mov ds,ax
        0xC7, 0x06, 0x64, 0x00, 0x12, 0x00, // mov word [64h],0012h
        0x8C, 0x0E, 0x66, 0x00, // mov [66h],cs
        0xCB, // retf
        0x90, 0x90, // pad to 0x12 - 3 = 15 bytes -> handler at 0x12
    ];
    rom[3..3 + 15].copy_from_slice(&init[..15]);
    rom[0x12..0x17].copy_from_slice(&[0xB8, 0xAD, 0xDE, 0xCD, 0x20]);
    let s = rom[..511].iter().fold(0u8, |a, b| a.wrapping_add(*b));
    rom[511] = 0u8.wrapping_sub(s);
    rom
}

#[test]
fn option_rom_scan_runs_init_and_hooked_int19_wins() {
    let mut m = Machine::new(CpuModel::I8086, FlatMemory::new(), NullIo);
    let mut b = Bios::new(BasicHost::new(), BiosConfig::default());
    // a bootable floppy exists too, but the ROM's INT 19h hook must take over
    b.host.attach_disk(0, floppy_with_boot(&[0xB8, 0xEF, 0xBE, 0xCD, 0x20]));
    let seg = load_option_rom(&mut m, &option_rom_hooking_int19(), None).unwrap();
    assert_eq!(seg, OPTION_ROM_START);
    assert_eq!(b.boot_hle(&mut m, 100_000), Stop::Host(STOP_EXIT));
    assert_eq!(m.cpu.ax(), 0xDEAD);
    assert_eq!(b.option_roms.len(), 1);
    assert_eq!(b.option_roms[0].seg, 0xC800);
    assert_eq!(b.option_roms[0].len, 512);
    assert!(b.option_roms[0].checksum_ok);
    assert_eq!(b.option_roms[0].init, Some(Stop::Returned));
}

#[test]
fn option_rom_checksum_and_placement() {
    let mut m = Machine::new(CpuModel::I8086, FlatMemory::new(), NullIo);
    let good = option_rom_hooking_int19();
    let mut bad = good.clone();
    bad[100] ^= 1;
    assert_eq!(load_option_rom(&mut m, &bad, None), Err(RomError::BadChecksum));
    assert_eq!(load_option_rom(&mut m, &[0; 512], None), Err(RomError::NotOptionRom));
    assert_eq!(
        load_option_rom(&mut m, &good, Some(0xC000)),
        Err(RomError::BadSegment(0xC000))
    );
    assert_eq!(
        load_option_rom(&mut m, &good, Some(0xC810)),
        Err(RomError::BadSegment(0xC810))
    );
    assert_eq!(load_option_rom(&mut m, &good, Some(0xD000)), Ok(0xD000));
    assert_eq!(load_option_rom(&mut m, &good, None), Ok(0xC800));
    assert_eq!(load_option_rom(&mut m, &good, None), Ok(0xC880), "next free 2 KB slot");
    // a ROM with a bad checksum already in memory is reported but not initialised
    m.mem_load(0xE000 * 16, &bad);
    let reports = scan_option_roms(&mut m, &mut (), 1000);
    let seg_list: Vec<u16> = reports.iter().map(|r| r.seg).collect();
    assert_eq!(seg_list, vec![0xC800, 0xC880, 0xD000, 0xE000]);
    assert!(!reports[3].checksum_ok);
    assert_eq!(reports[3].init, None);
}

trait MemLoad {
    fn mem_load(&mut self, addr: u32, d: &[u8]);
}
impl MemLoad for M {
    fn mem_load(&mut self, addr: u32, d: &[u8]) {
        use x86_realmode::Memory;
        self.mem.load(addr, d);
    }
}

#[test]
fn option_rom_scan_skips_by_declared_length() {
    let mut m = Machine::new(CpuModel::I8086, FlatMemory::new(), NullIo);
    // 4 KB option ROM (8 blocks) at C800 with a signature-looking decoy inside the second 2 KB
    let mut rom = vec![0u8; 4096];
    rom[0] = 0x55;
    rom[1] = 0xAA;
    rom[2] = 8;
    rom[3] = 0xCB; // retf
    rom[2048] = 0x55;
    rom[2049] = 0xAA;
    rom[2050] = 1;
    let s = rom[..4095].iter().fold(0u8, |a, b| a.wrapping_add(*b));
    rom[4095] = 0u8.wrapping_sub(s);
    m.mem_load(0xC8000, &rom);
    m.cpu.set_ss(0x30);
    m.cpu.set_sp(0x100);
    let r = scan_option_roms(&mut m, &mut (), 1000);
    assert_eq!(r.len(), 1, "decoy inside the first ROM is not scanned");
    assert_eq!(r[0].len, 4096);
    assert_eq!(r[0].init, Some(Stop::Returned));
}

// ------------------------------------------------------------------ ROM boot plumbing

#[test]
fn load_rom_places_image_at_top_of_memory() {
    let mut m = Machine::new(CpuModel::I8086, FlatMemory::new(), NullIo);
    let mut img = vec![0xAAu8; 8192];
    img[0] = 0x11;
    let info = load_rom(&mut m, &img, None).unwrap();
    assert_eq!(info.base, 0xFE000);
    assert!(info.covers_reset_vector);
    assert!(!info.checksum_ok);
    assert_eq!(m.mem_read(0xFE000), 0x11);
    assert_eq!(m.mem_read(0xFFFFF), 0xAA);
    let img64 = vec![0u8; 65536];
    assert_eq!(load_rom(&mut m, &img64, None).unwrap().base, 0xF0000);
    assert!(load_rom(&mut m, &img64, None).unwrap().checksum_ok);
    assert_eq!(load_rom(&mut m, &[0; 1000], None), Err(RomError::BadSize(1000)));
    assert_eq!(load_rom(&mut m, &vec![0; 12288], None), Err(RomError::BadSize(12288)));
    assert!(matches!(
        load_rom(&mut m, &img, Some(0xFF000)),
        Err(RomError::BadBase { .. })
    ));
    let info = load_rom(&mut m, &img, Some(0xF8000)).unwrap();
    assert!(!info.covers_reset_vector);
}

#[test]
fn reset_runs_the_rom_from_the_reset_vector() {
    let mut m = Machine::new(CpuModel::I8086, FlatMemory::new(), NullIo);
    let mut b = Bios::new(BasicHost::new(), BiosConfig::default());
    let mut rom = vec![0xFFu8; 8192];
    // F000:E000: mov ax,1234h ; mov dx,5678h ; hlt
    rom[..7].copy_from_slice(&[0xB8, 0x34, 0x12, 0xBA, 0x78, 0x56, 0xF4]);
    // F000:FFF0: jmp far F000:E000
    rom[0x1FF0..0x1FF5].copy_from_slice(&[0xEA, 0x00, 0xE0, 0x00, 0xF0]);
    let info = load_rom(&mut m, &rom, None).unwrap();
    protect_rom_flat(&mut m, &info);
    m.cpu.set_ax(0x9999);
    reset(&mut m);
    assert_eq!((m.cpu.cs(), m.cpu.ip), (0xF000, 0xFFF0));
    assert_eq!(m.cpu.ax(), 0);
    assert_eq!(b.start(&mut m, BootMode::Rom, 100), Stop::Halted);
    assert_eq!((m.cpu.ax(), m.cpu.dx()), (0x1234, 0x5678));
    // ROM is read-only to the CPU
    m.write8(0xF000, 0xE000, 0);
    assert_eq!(m.mem_read(0xFE000), 0xB8);
}

// ------------------------------------------------------------------ motherboard devices

#[test]
fn pic_masks_vectors_and_eoi() {
    let mut bus = PcBus::new(NullIo);
    assert_eq!(bus.in8(0x21), 0xFF, "reset: all masked");
    // ICW1..ICW4 for a PC: base 08h
    bus.out8(0x20, 0x13);
    bus.out8(0x21, 0x08);
    bus.out8(0x21, 0x09);
    assert_eq!(bus.in8(0x21), 0x00, "ICW1 clears the mask");
    // keyboard reset: clock low then released; the 0AAh answer comes via poll_irq
    bus.out8(0x61, 0x00);
    bus.out8(0x61, 0xC0);
    bus.out8(0x61, 0x40);
    bus.out8(0x21, 0xFD); // unmask IRQ1 only
    assert_eq!(bus.poll_irq(), Some(0x09));
    assert_eq!(bus.in8(0x60), 0xAA);
    bus.out8(0x20, 0x20);
    bus.out8(0x61, 0xC0); // acknowledge
    bus.out8(0x61, 0x40);
    assert_eq!(bus.in8(0x60), 0x00);
    bus.out8(0x21, 0xFC); // unmask IRQ0, IRQ1
    assert_eq!(bus.in8(0x21), 0xFC);
    bus.raise_timer_irq();
    bus.push_scancode(0x1E);
    assert_eq!(bus.poll_irq(), Some(0x08));
    assert_eq!(bus.poll_irq(), None, "IRQ1 blocked until EOI of IRQ0");
    bus.out8(0x20, 0x0B); // OCW3: read ISR
    assert_eq!(bus.in8(0x20), 0x01);
    bus.out8(0x20, 0x20); // EOI
    assert_eq!(bus.in8(0x20), 0x00);
    assert_eq!(bus.poll_irq(), Some(0x09));
    assert_eq!(bus.in8(0x60), 0x1E);
    bus.out8(0x61, 0xC0); // ack: latch clears
    assert_eq!(bus.in8(0x60), 0x00);
}

#[test]
fn pit_latch_reads_decrement() {
    let mut bus = PcBus::new(NullIo);
    bus.out8(0x43, 0x34); // ch0, lo/hi, mode 2
    bus.out8(0x40, 0x00);
    bus.out8(0x40, 0x00); // reload 65536
    let read = |bus: &mut PcBus<NullIo>| {
        bus.out8(0x43, 0x00); // latch
        let lo = bus.in8(0x40) as u16;
        let hi = bus.in8(0x40) as u16;
        hi << 8 | lo
    };
    let a = read(&mut bus);
    let b = read(&mut bus);
    assert!(b < a, "counter decrements: {a:04X} then {b:04X}");
    bus.pit.advance(100);
    assert!(read(&mut bus) < b);
    // channel 2 as a one-shot: OUT2 reaches the PPI status bit
    bus.out8(0x43, 0xB0); // ch2, lo/hi, mode 0
    bus.out8(0x42, 0x10);
    bus.out8(0x42, 0x00);
    assert_eq!(bus.in8(0x62) & 0x20, 0);
    bus.pit.advance(0x20);
    assert_eq!(bus.in8(0x62) & 0x20, 0x20);
}

#[test]
fn ppi_switches_cga_status_and_dma_registers() {
    let mut bus = PcBus::new(NullIo);
    bus.ppi.xt_style = false;
    bus.set_switches(0x6D, 0x0B);
    bus.out8(0x61, 0x80);
    assert_eq!(bus.in8(0x60), 0x6D, "SW1 when port 61h bit 7 set");
    bus.out8(0x61, 0x00);
    assert_eq!(bus.in8(0x62) & 0x0F, 0x0B);
    // XT wiring: one bank on port 62h, nibble chosen by port 61h bit 3
    let mut xt = PcBus::new(NullIo);
    xt.configure(&BiosConfig::default());
    xt.out8(0x61, 0x00);
    assert_eq!(xt.in8(0x62) & 0x0F, 0x01, "IPL floppy bit");
    xt.out8(0x61, 0x08);
    assert_eq!(xt.in8(0x62) & 0x0F, 0x02, "video 10b = CGA 80x25, one floppy");
    // CGA status toggles so retrace loops end
    let mut seen = std::collections::BTreeSet::new();
    for _ in 0..16 {
        seen.insert(bus.in8(0x3DA) & 9);
    }
    assert!(seen.contains(&0) && seen.contains(&1) && seen.contains(&8));
    bus.out8(0x3D4, 0x0A);
    bus.out8(0x3D5, 0x2D);
    assert_eq!(bus.in8(0x3D5), 0x2D);
    // DMA address register flip-flop + page register
    bus.out8(0x0C, 0);
    bus.out8(0x04, 0x34);
    bus.out8(0x04, 0x12);
    bus.out8(0x0C, 0);
    assert_eq!(bus.in8(0x04), 0x34);
    assert_eq!(bus.in8(0x04), 0x12);
    bus.out8(0x81, 0x07);
    assert_eq!(bus.in8(0x81), 0x07);
}

#[test]
fn registered_devices_override_builtins_and_fallback_gets_the_rest() {
    struct Dev(u8);
    impl PortDevice for Dev {
        fn read(&mut self, _p: u16) -> u8 {
            self.0
        }
        fn write(&mut self, _p: u16, v: u8) {
            self.0 = v
        }
    }
    let mut bus = PcBus::new(NullIo);
    bus.register(0x3F8, 0x3FF, Box::new(Dev(0x42)));
    assert_eq!(bus.in8(0x3F9), 0x42);
    bus.register(0x21, 0x21, Box::new(Dev(0x99)));
    assert_eq!(bus.in8(0x21), 0x99, "registered device wins over the built-in PIC");
    assert_eq!(bus.in8(0x300), 0xFF, "fallback bus");
}

// ------------------------------------------------------------------ a radio-programmer style program

#[test]
fn program_finds_com1_in_the_bda() {
    let (mut m, mut b) = setup(BiosConfig::default());
    // xor ax,ax ; mov es,ax ; mov ax,[es:0400h] ; mov [0200h],ax ; int 20h  (reads BDA 0040:0000)
    let code = [
        0x31, 0xC0, 0x8E, 0xC0, 0x26, 0xA1, 0x00, 0x04, 0xA3, 0x00, 0x02, 0xCD, 0x20,
    ];
    assert_eq!(run_com(&mut m, &mut b, &code), Stop::Host(STOP_EXIT));
    assert_eq!(m.read16(0x0800, 0x200), 0x3F8);
}

#[cfg(feature = "uart")]
mod serial {
    use super::*;
    use x86_realmode::uart::{SerialBackend, Uart16550};

    #[derive(Default)]
    struct Wire {
        tx: Vec<u8>,
    }
    impl SerialBackend for Wire {
        fn write_byte(&mut self, b: u8) {
            self.tx.push(b)
        }
        fn read_byte(&mut self) -> Option<u8> {
            None
        }
    }
    struct Host {
        com1: Uart16550<Wire>,
    }
    impl BiosHost for Host {
        fn serial(&mut self, cpu: &mut x86_realmode::Cpu, port: u8) -> bool {
            port == 0 && x86_realmode::uart::int14(cpu, &mut self.com1)
        }
    }

    #[test]
    fn int14_goes_through_the_uart_helper() {
        let mut m = Machine::new(CpuModel::I8086, FlatMemory::new(), NullIo);
        let mut b = Bios::new(
            Host {
                com1: Uart16550::new(Wire::default()),
            },
            BiosConfig::default(),
        );
        b.init(&mut m);
        // mov ah,1 ; mov al,'Q' ; xor dx,dx ; int 14h ; int 20h
        let code = [0xB4, 0x01, 0xB0, b'Q', 0x31, 0xD2, 0xCD, 0x14, 0xCD, 0x20];
        loader::load_com(&mut m, &code, 0x0800, b"").unwrap();
        assert_eq!(m.run(&mut b, 10_000), Stop::Host(STOP_EXIT));
        assert_eq!(b.host.com1.backend.tx, b"Q");
        assert_eq!(m.cpu.ah() & 0x80, 0, "send succeeded");
        // COM2 has no host serial: timeout
        loader::load_com(
            &mut m,
            &[0xB4, 0x03, 0xBA, 0x01, 0x00, 0xCD, 0x14, 0xCD, 0x20],
            0x0800,
            b"",
        )
        .unwrap();
        m.run(&mut b, 10_000);
        assert_eq!(m.cpu.ah(), 0x80);
    }
}
