//! Unit tests per instruction group, with flag checks. Code is hand-assembled; each snippet
//! ends in HLT (F4).

use x86_realmode::flags::*;
use x86_realmode::loader;
use x86_realmode::*;

type M = Machine<FlatMemory, NullIo>;
const CODE: u16 = 0x1000;

fn mk(model: CpuModel, code: &[u8]) -> M {
    let mut m = Machine::new(model, FlatMemory::new(), NullIo);
    loader::load_raw(&mut m, CODE, 0, code);
    m.cpu.set_cs(CODE);
    m.cpu.set_ds(0x3000);
    m.cpu.set_es(0x4000);
    m.cpu.set_ss(0x2000);
    m.cpu.set_sp(0xFFFE);
    m.cpu.ip = 0;
    m
}
fn run_model(model: CpuModel, code: &[u8]) -> M {
    let mut m = mk(model, code);
    let s = m.run(&mut (), 100_000);
    assert_eq!(s, Stop::Halted, "stopped with {s}");
    m
}
fn run(code: &[u8]) -> M {
    run_model(CpuModel::I80386, code)
}
fn f(m: &M, fl: u32) -> bool {
    m.cpu.flags & fl != 0
}
fn arith(m: &M) -> u32 {
    m.cpu.flags & ARITH
}

// ---------------- arithmetic / logic ----------------

#[test]
fn add_sets_all_flags() {
    // mov al,7Fh ; add al,1
    let m = run(&[0xB0, 0x7F, 0x04, 0x01, 0xF4]);
    assert_eq!(m.cpu.al(), 0x80);
    assert_eq!(arith(&m), OF | SF | AF);
    // mov al,FFh ; add al,1 -> 0, CF ZF AF PF
    let m = run(&[0xB0, 0xFF, 0x04, 0x01, 0xF4]);
    assert_eq!(arith(&m), CF | ZF | AF | PF);
}

#[test]
fn sub_cmp_borrow() {
    // mov ax,0 ; sub ax,1
    let m = run(&[0xB8, 0, 0, 0x2D, 1, 0, 0xF4]);
    assert_eq!(m.cpu.ax(), 0xFFFF);
    assert_eq!(arith(&m), CF | SF | AF | PF);
    // mov ax,8000h ; cmp ax,1 -> OF (signed overflow), AX unchanged
    let m = run(&[0xB8, 0x00, 0x80, 0x3D, 1, 0, 0xF4]);
    assert_eq!(m.cpu.ax(), 0x8000);
    assert!(f(&m, OF) && !f(&m, CF) && !f(&m, SF));
}

#[test]
fn adc_sbb_chain() {
    // mov ax,FFFFh ; mov dx,0 ; add ax,1 ; adc dx,0
    let m = run(&[0xB8, 0xFF, 0xFF, 0xBA, 0, 0, 0x05, 1, 0, 0x83, 0xD2, 0x00, 0xF4]);
    assert_eq!((m.cpu.dx(), m.cpu.ax()), (1, 0));
    // mov ax,0 ; mov dx,1 ; sub ax,1 ; sbb dx,0  -> 0000:FFFF
    let m = run(&[0xB8, 0, 0, 0xBA, 1, 0, 0x2D, 1, 0, 0x83, 0xDA, 0x00, 0xF4]);
    assert_eq!((m.cpu.dx(), m.cpu.ax()), (0, 0xFFFF));
}

#[test]
fn inc_dec_keep_carry() {
    // stc ; mov al,FFh ; inc al ;
    let m = run(&[0xF9, 0xB0, 0xFF, 0xFE, 0xC0, 0xF4]);
    assert_eq!(m.cpu.al(), 0);
    assert!(f(&m, CF) && f(&m, ZF) && f(&m, AF));
    // clc ; mov bx,8000h ; dec bx  -> 7FFF, OF
    let m = run(&[0xF8, 0xBB, 0x00, 0x80, 0x4B, 0xF4]);
    assert_eq!(m.cpu.bx(), 0x7FFF);
    assert!(f(&m, OF) && !f(&m, CF));
}

#[test]
fn logic_clears_cf_of() {
    // stc ; mov al,0Fh ; and al,F0h
    let m = run(&[0xF9, 0xB0, 0x0F, 0x24, 0xF0, 0xF4]);
    assert_eq!(m.cpu.al(), 0);
    assert_eq!(arith(&m) & !AF, ZF | PF);
    // mov al,55h ; xor al,FFh ; test al,80h
    let m = run(&[0xB0, 0x55, 0x34, 0xFF, 0xA8, 0x80, 0xF4]);
    assert_eq!(m.cpu.al(), 0xAA);
    assert!(f(&m, SF) && !f(&m, ZF));
    // mov al,1 ; neg al -> FF, CF ; not al -> 00, flags unchanged
    let m = run(&[0xB0, 0x01, 0xF6, 0xD8, 0xF6, 0xD0, 0xF4]);
    assert_eq!(m.cpu.al(), 0x00);
    assert!(f(&m, CF) && f(&m, SF));
}

// ---------------- shifts / rotates ----------------

#[test]
fn shifts_and_rotates() {
    // mov al,81h ; rol al,1 -> 03 CF=1 OF=1
    let m = run(&[0xB0, 0x81, 0xD0, 0xC0, 0xF4]);
    assert_eq!(m.cpu.al(), 0x03);
    assert!(f(&m, CF) && f(&m, OF));
    // mov al,80h ; mov cl,3 ; sar al,cl -> F0
    let m = run(&[0xB0, 0x80, 0xB1, 3, 0xD2, 0xF8, 0xF4]);
    assert_eq!(m.cpu.al(), 0xF0);
    assert!(!f(&m, CF) && f(&m, SF));
    // mov ax,8001h ; shr ax,4 (186+ C1 /5 ib)
    let m = run(&[0xB8, 0x01, 0x80, 0xC1, 0xE8, 4, 0xF4]);
    assert_eq!(m.cpu.ax(), 0x0800);
    assert!(!f(&m, CF));
    // clc ; mov al,1 ; rcr al,1 -> 0, CF=1
    let m = run(&[0xF8, 0xB0, 1, 0xD0, 0xD8, 0xF4]);
    assert_eq!(m.cpu.al(), 0);
    assert!(f(&m, CF));
    // stc ; mov al,80h ; rcl al,1 -> 01, CF=1, OF = 0^1
    let m = run(&[0xF9, 0xB0, 0x80, 0xD0, 0xD0, 0xF4]);
    assert_eq!(m.cpu.al(), 0x01);
    assert!(f(&m, CF) && f(&m, OF));
    // shl ax,1 with result sign change -> OF
    let m = run(&[0xB8, 0x00, 0x40, 0xD1, 0xE0, 0xF4]);
    assert_eq!(m.cpu.ax(), 0x8000);
    assert!(f(&m, OF) && !f(&m, CF));
}

#[test]
fn shift_count_masking_by_model() {
    // mov ax,1 ; mov cl,33 ; shl ax,cl
    let code = [0xB8, 1, 0, 0xB1, 33, 0xD3, 0xE0, 0xF4];
    assert_eq!(run_model(CpuModel::I8086, &code).cpu.ax(), 0); // 33 real shifts
    assert_eq!(run_model(CpuModel::I80186, &code).cpu.ax(), 2); // masked to 1
}

// ---------------- multiply / divide ----------------

#[test]
fn mul_imul() {
    // mov ax,1234h ; mov bx,10h ; mul bx
    let m = run(&[0xB8, 0x34, 0x12, 0xBB, 0x10, 0, 0xF7, 0xE3, 0xF4]);
    assert_eq!((m.cpu.dx(), m.cpu.ax()), (0x0001, 0x2340));
    assert!(f(&m, CF) && f(&m, OF));
    // mov al,-2 ; mov bl,3 ; imul bl -> FFFA, no overflow
    let m = run(&[0xB0, 0xFE, 0xB3, 3, 0xF6, 0xEB, 0xF4]);
    assert_eq!(m.cpu.ax(), 0xFFFA);
    assert!(!f(&m, CF) && !f(&m, OF));
    // mov al,100 ; mov bl,2 ; imul bl -> 200 overflows signed byte
    let m = run(&[0xB0, 100, 0xB3, 2, 0xF6, 0xEB, 0xF4]);
    assert_eq!(m.cpu.ax(), 200);
    assert!(f(&m, CF) && f(&m, OF));
}

#[test]
fn div_idiv() {
    // mov dx,0 ; mov ax,100 ; mov cx,7 ; div cx
    let m = run(&[0xBA, 0, 0, 0xB8, 100, 0, 0xB9, 7, 0, 0xF7, 0xF1, 0xF4]);
    assert_eq!((m.cpu.ax(), m.cpu.dx()), (14, 2));
    // mov ax,-100 ; cwd ; mov cx,7 ; idiv cx -> -14 r -2
    let m = run(&[0xB8, 0x9C, 0xFF, 0x99, 0xB9, 7, 0, 0xF7, 0xF9, 0xF4]);
    assert_eq!((m.cpu.ax(), m.cpu.dx()), (0xFFF2, 0xFFFE));
}

fn divide_error(model: CpuModel) -> (u16, M) {
    // handler at 1000:0100 = HLT ; main: mov bl,0 ; div bl
    let mut m = mk(model, &[0xB3, 0x00, 0xF6, 0xF3, 0xF4]);
    m.write_bytes(CODE, 0x100, &[0xF4]);
    m.write16(0, 0, 0x0100);
    m.write16(0, 2, CODE);
    assert_eq!(m.run(&mut (), 100), Stop::Halted);
    let ret_ip = m.read16(0x2000, m.cpu.sp());
    (ret_ip, m)
}

#[test]
fn divide_error_return_address_by_model() {
    let (ip, m) = divide_error(CpuModel::I8086);
    assert_eq!(ip, 4, "8086 pushes the next instruction");
    assert_eq!(m.cpu.ip, 0x101);
    let (ip, _) = divide_error(CpuModel::I80286);
    assert_eq!(ip, 2, "286 pushes the faulting instruction");
}

#[test]
fn divide_error_unhandled_stops_at_instruction() {
    let mut m = mk(CpuModel::I80286, &[0xB3, 0x00, 0xF6, 0xF3, 0xF4]);
    let s = m.run(&mut (), 100);
    assert_eq!(
        s,
        Stop::UnhandledInterrupt {
            vector: 0,
            cs: CODE,
            ip: 2
        }
    );
    assert_eq!(m.cpu.ip, 2);
}

// ---------------- BCD ----------------

#[test]
fn bcd_adjust() {
    // mov al,19h ; add al,28h ; daa -> 47h
    let m = run(&[0xB0, 0x19, 0x04, 0x28, 0x27, 0xF4]);
    assert_eq!(m.cpu.al(), 0x47);
    assert!(!f(&m, CF));
    // mov al,99h ; add al,1 ; daa -> 00, CF
    let m = run(&[0xB0, 0x99, 0x04, 0x01, 0x27, 0xF4]);
    assert_eq!(m.cpu.al(), 0x00);
    assert!(f(&m, CF));
    // mov al,47h ; sub al,28h ; das -> 19h
    let m = run(&[0xB0, 0x47, 0x2C, 0x28, 0x2F, 0xF4]);
    assert_eq!(m.cpu.al(), 0x19);
    // mov ax,0009h ; add al,8 ; aaa -> 0107h, CF AF
    for model in [CpuModel::I8086, CpuModel::I80386] {
        let m = run_model(model, &[0xB8, 9, 0, 0x04, 8, 0x37, 0xF4]);
        assert_eq!(m.cpu.ax(), 0x0107);
        assert!(f(&m, CF) && f(&m, AF));
    }
    // mov ax,0102h ; sub al,5 ; aas -> 0007h
    let m = run(&[0xB8, 2, 1, 0x2C, 5, 0x3F, 0xF4]);
    assert_eq!(m.cpu.ax(), 0x0007);
    // mov al,63 ; aam -> 0603h ; aad -> 003Fh
    let m = run(&[0xB0, 63, 0xD4, 0x0A, 0xF4]);
    assert_eq!(m.cpu.ax(), 0x0603);
    let m = run(&[0xB8, 3, 6, 0xD5, 0x0A, 0xF4]);
    assert_eq!(m.cpu.ax(), 63);
}

// ---------------- strings ----------------

#[test]
fn rep_movsb_and_direction() {
    // ds:0 = "HELLO"; mov si,0 ; mov di,10h ; mov cx,5 ; cld ; rep movsb
    let mut m = mk(
        CpuModel::I80386,
        &[0xBE, 0, 0, 0xBF, 0x10, 0, 0xB9, 5, 0, 0xFC, 0xF3, 0xA4, 0xF4],
    );
    m.write_bytes(0x3000, 0, b"HELLO");
    assert_eq!(m.run(&mut (), 100), Stop::Halted);
    let mut b = [0u8; 5];
    m.read_bytes(0x4000, 0x10, &mut b);
    assert_eq!(&b, b"HELLO");
    assert_eq!((m.cpu.cx(), m.cpu.si(), m.cpu.di()), (0, 5, 0x15));
    // backwards word copy: std ; mov si,2 ; mov di,22h ; mov cx,2 ; rep movsw
    let mut m = mk(
        CpuModel::I80386,
        &[0xFD, 0xBE, 2, 0, 0xBF, 0x22, 0, 0xB9, 2, 0, 0xF3, 0xA5, 0xF4],
    );
    m.write_bytes(0x3000, 0, &[1, 2, 3, 4]);
    m.run(&mut (), 100);
    let mut b = [0u8; 4];
    m.read_bytes(0x4000, 0x20, &mut b);
    assert_eq!(b, [1, 2, 3, 4]);
    assert_eq!(m.cpu.di(), 0x1E);
}

#[test]
fn repne_scasb_and_repe_cmpsb() {
    // es:0 = "ABCDEF" ; mov di,0 ; mov cx,6 ; mov al,'D' ; repne scasb
    let mut m = mk(
        CpuModel::I80386,
        &[0xBF, 0, 0, 0xB9, 6, 0, 0xB0, b'D', 0xF2, 0xAE, 0xF4],
    );
    m.write_bytes(0x4000, 0, b"ABCDEF");
    m.run(&mut (), 100);
    assert!(f(&m, ZF));
    assert_eq!((m.cpu.di(), m.cpu.cx()), (4, 2));
    // ds:0 "ABCX", es:0 "ABCY": mov si,0 ; mov di,0 ; mov cx,4 ; repe cmpsb
    let mut m = mk(
        CpuModel::I80386,
        &[0xBE, 0, 0, 0xBF, 0, 0, 0xB9, 4, 0, 0xF3, 0xA6, 0xF4],
    );
    m.write_bytes(0x3000, 0, b"ABCX");
    m.write_bytes(0x4000, 0, b"ABCY");
    m.run(&mut (), 100);
    assert!(!f(&m, ZF) && f(&m, CF)); // 'X' < 'Y'
    assert_eq!((m.cpu.si(), m.cpu.cx()), (4, 0));
}

#[test]
fn segment_override_and_stos_lods() {
    // mov si,0 ; es: lodsb (26 AC) reads ES:SI ; mov di,8 ; stosb
    let mut m = mk(CpuModel::I80386, &[0xBE, 0, 0, 0x26, 0xAC, 0xBF, 8, 0, 0xAA, 0xF4]);
    m.write8(0x4000, 0, 0x77);
    m.write8(0x3000, 0, 0x11);
    m.run(&mut (), 100);
    assert_eq!(m.cpu.al(), 0x77);
    assert_eq!(m.read8(0x4000, 8), 0x77);
    // cs: mov al,[0007]  (2E A0 07 00) ; data byte at CS:7
    let m = run(&[0x2E, 0xA0, 0x07, 0x00, 0xF4, 0x90, 0x90, 0xAB]);
    assert_eq!(m.cpu.al(), 0xAB);
    // [bp+2] defaults to SS: mov bp,0 ; mov al,[bp+2] (8A 46 02)
    let mut m = mk(CpuModel::I80386, &[0xBD, 0, 0, 0x8A, 0x46, 0x02, 0xF4]);
    m.write8(0x2000, 2, 0x5C);
    m.run(&mut (), 100);
    assert_eq!(m.cpu.al(), 0x5C);
}

// ---------------- control flow ----------------

#[test]
fn loop_jcxz_jcc() {
    // mov cx,5 ; xor ax,ax ; L: inc ax ; loop L ; jcxz +1 ; hlt ; hlt
    let m = run(&[0xB9, 5, 0, 0x31, 0xC0, 0x40, 0xE2, 0xFD, 0xE3, 0x01, 0xF4, 0xF4]);
    assert_eq!(m.cpu.ax(), 5);
    assert_eq!(m.cpu.ip, 12); // jcxz taken past first HLT
                              // mov al,5 ; cmp al,7 ; jl +2 ; mov bl,1 ; hlt
    let m = run(&[0xB0, 5, 0x3C, 7, 0x7C, 0x02, 0xB3, 1, 0xF4]);
    assert_eq!(m.cpu.bl(), 0);
}

#[test]
fn call_ret_far_and_near() {
    // call 0010h (E8 rel) ; hlt ... at 10h: mov ax,1 ; ret
    let mut code = vec![0xE8, 0x0D, 0x00, 0xF4];
    code.resize(0x10, 0x90);
    code.extend_from_slice(&[0xB8, 1, 0, 0xC3]);
    let m = run(&code);
    assert_eq!((m.cpu.ax(), m.cpu.ip, m.cpu.sp()), (1, 4, 0xFFFE));
    // call far 1000:0020 ; hlt ; at 20h: mov bx,2 ; retf 2 (after pushing a word)
    let mut code = vec![0x6A, 0x00, 0x9A, 0x20, 0x00, 0x00, 0x10, 0xF4];
    code.resize(0x20, 0x90);
    code.extend_from_slice(&[0xBB, 2, 0, 0xCA, 2, 0]);
    let m = run(&code);
    assert_eq!((m.cpu.bx(), m.cpu.sp()), (2, 0xFFFE));
}

#[test]
fn int_iret_through_ivt() {
    // handler at 1000:0200: mov bx,55h ; iret.  main: stc ; int 60h ; hlt
    let mut m = mk(CpuModel::I8086, &[0xF9, 0xCD, 0x60, 0xF4]);
    m.write_bytes(CODE, 0x200, &[0xBB, 0x55, 0, 0xCF]);
    m.write16(0, 0x60 * 4, 0x200);
    m.write16(0, 0x60 * 4 + 2, CODE);
    m.cpu.flags |= IF;
    assert_eq!(m.run(&mut (), 100), Stop::Halted);
    assert_eq!(m.cpu.bx(), 0x55);
    assert!(f(&m, CF) && f(&m, IF));
    assert_eq!(m.cpu.sp(), 0xFFFE);
}

#[test]
fn interrupt_hook_native_service() {
    struct H;
    impl Hooks<FlatMemory, NullIo> for H {
        fn interrupt(&mut self, m: &mut M, v: u8) -> IntAction {
            if v == 0x21 && m.cpu.ah() == 0x30 {
                m.cpu.set_ax(0x0005);
                m.cpu.set_cf(false);
                IntAction::Handled
            } else {
                IntAction::Chain
            }
        }
    }
    // stc ; mov ah,30h ; int 21h ; hlt
    let mut m = mk(CpuModel::I80286, &[0xF9, 0xB4, 0x30, 0xCD, 0x21, 0xF4]);
    assert_eq!(m.run(&mut H, 100), Stop::Halted);
    assert_eq!(m.cpu.ax(), 5);
    assert!(!f(&m, CF));
    assert_eq!(m.cpu.sp(), 0xFFFE);
}

// ---------------- 80186 ----------------

#[test]
fn pusha_popa_enter_leave() {
    // mov ax,1 ; mov bx,2 ; pusha ; xor ax,ax ; xor bx,bx ; popa ; hlt
    let m = run(&[0xB8, 1, 0, 0xBB, 2, 0, 0x60, 0x31, 0xC0, 0x31, 0xDB, 0x61, 0xF4]);
    assert_eq!((m.cpu.ax(), m.cpu.bx(), m.cpu.sp()), (1, 2, 0xFFFE));
    // mov bp,1234h ; enter 8,0 ; mov cx,sp ; mov dx,bp ; leave ; hlt
    let m = run(&[0xBD, 0x34, 0x12, 0xC8, 8, 0, 0, 0x89, 0xE1, 0x89, 0xEA, 0xC9, 0xF4]);
    assert_eq!(m.cpu.dx(), 0xFFFC);
    assert_eq!(m.cpu.cx(), 0xFFFC - 8);
    assert_eq!((m.cpu.bp(), m.cpu.sp()), (0x1234, 0xFFFE));
    // enter 4,2 nests one frame pointer
    let m = run(&[0xBD, 0x00, 0xF0, 0xC8, 4, 0, 2, 0xF4]);
    assert_eq!(m.cpu.bp(), 0xFFFC);
    assert_eq!(m.cpu.sp(), 0xFFFC - 2 - 2 - 4);
}

#[test]
fn push_imm_imul_imm_bound() {
    // push 1234h ; push -1 ; pop cx ; pop dx ; mov bx,7 ; imul ax,bx,-3 ; hlt
    let m = run(&[
        0x68, 0x34, 0x12, 0x6A, 0xFF, 0x59, 0x5A, 0xBB, 7, 0, 0x6B, 0xC3, 0xFD, 0xF4,
    ]);
    assert_eq!((m.cpu.cx(), m.cpu.dx(), m.cpu.ax()), (0xFFFF, 0x1234, (-21i16) as u16));
    assert!(!f(&m, OF));
    // bound ax,[0] with [0]=-5,[2]=5: ax=3 ok, ax=9 -> INT 5
    let code = [0xB8, 3, 0, 0x62, 0x06, 0, 0, 0xB8, 9, 0, 0x62, 0x06, 0, 0, 0xF4];
    let mut m = mk(CpuModel::I80186, &code);
    m.write16(0x3000, 0, (-5i16) as u16);
    m.write16(0x3000, 2, 5);
    let s = m.run(&mut (), 100);
    assert_eq!(
        s,
        Stop::UnhandledInterrupt {
            vector: 5,
            cs: CODE,
            ip: 10
        }
    );
}

#[test]
fn model_differences() {
    // push sp ; pop ax
    assert_eq!(run_model(CpuModel::I8086, &[0x54, 0x58, 0xF4]).cpu.ax(), 0xFFFC);
    assert_eq!(run_model(CpuModel::I80286, &[0x54, 0x58, 0xF4]).cpu.ax(), 0xFFFE);
    // 8086: 60h aliases JO; with OF clear it falls through
    let m = run_model(CpuModel::I8086, &[0x60, 0x01, 0xF4, 0xF4]);
    assert_eq!(m.cpu.ip, 3);
    // 186: 0F is invalid -> stop at the instruction
    let mut m = mk(CpuModel::I80186, &[0x90, 0x0F, 0xB6, 0xC3]);
    assert_eq!(
        m.run(&mut (), 10),
        Stop::InvalidOpcode {
            cs: CODE,
            ip: 1,
            opcode: 0x0F
        }
    );
    // PUSHF upper bits: 8086 sets 12-15, 286 clears them
    assert_eq!(
        run_model(CpuModel::I8086, &[0x9C, 0x58, 0xF4]).cpu.ax() & 0xF000,
        0xF000
    );
    assert_eq!(run_model(CpuModel::I80286, &[0x9C, 0x58, 0xF4]).cpu.ax() & 0xF000, 0);
}

// ---------------- 80386 real mode ----------------

#[test]
fn i386_extensions() {
    // mov bl,F0h ; movzx ax,bl ; movsx cx,bl
    let m = run(&[0xB3, 0xF0, 0x0F, 0xB6, 0xC3, 0x0F, 0xBE, 0xCB, 0xF4]);
    assert_eq!((m.cpu.ax(), m.cpu.cx()), (0x00F0, 0xFFF0));
    // mov eax,12345678h ; mov ebx,0F0000001h ; add eax,ebx -> 0x02345679 CF
    let m = run(&[
        0x66, 0xB8, 0x78, 0x56, 0x34, 0x12, 0x66, 0xBB, 0x01, 0, 0, 0xF0, 0x66, 0x01, 0xD8, 0xF4,
    ]);
    assert_eq!(m.cpu.regs[0], 0x0234_5679);
    assert!(f(&m, CF));
    // xor ax,ax ; jz near +0100h (0F 84 rel16)
    let mut code = vec![0x31, 0xC0, 0x0F, 0x84, 0x00, 0x01];
    code.resize(0x106, 0x90);
    code.push(0xF4);
    let mut m = mk(CpuModel::I80386, &code);
    m.write8(CODE, 6, 0xF4);
    m.run(&mut (), 100);
    assert_eq!(m.cpu.ip, 0x107);
    // stc ; setc al ; bt ax,0 ; mov bx,8 ; bsf cx,bx
    let m = run(&[
        0xF9, 0x0F, 0x92, 0xC0, 0x0F, 0xBA, 0xE0, 0x00, 0xBB, 8, 0, 0x0F, 0xBC, 0xCB, 0xF4,
    ]);
    assert_eq!((m.cpu.al(), m.cpu.cx()), (1, 3));
    assert!(f(&m, CF) && !f(&m, ZF));
    // mov ax,1234h ; mov bx,0ABCDh ; shld ax,bx,4 -> 234A
    let m = run(&[0xB8, 0x34, 0x12, 0xBB, 0xCD, 0xAB, 0x0F, 0xA4, 0xD8, 4, 0xF4]);
    assert_eq!(m.cpu.ax(), 0x234A);
    // 32-bit mul: mov eax,10000h ; mov ecx,10000h ; mul ecx -> edx=1, eax=0
    let m = run(&[0x66, 0xB8, 0, 0, 1, 0, 0x66, 0xB9, 0, 0, 1, 0, 0x66, 0xF7, 0xE1, 0xF4]);
    assert_eq!((m.cpu.regs[2], m.cpu.regs[0]), (1, 0));
    // push fs/pop fs and mov fs via gs: mov ax,1234h ; mov fs,ax ; push fs ; pop gs
    let m = run(&[0xB8, 0x34, 0x12, 0x8E, 0xE0, 0x0F, 0xA0, 0x0F, 0xA9, 0xF4]);
    assert_eq!(m.cpu.gs(), 0x1234);
    // 67h address-size prefix is reported, not mis-executed
    let mut m = mk(CpuModel::I80386, &[0x67, 0x8B, 0x00, 0xF4]);
    assert!(matches!(m.run(&mut (), 10), Stop::Unsupported { ip: 0, .. }));
}

// ---------------- execution API ----------------

#[test]
fn call_far_and_near_sentinels() {
    // far proc at 0: inc ax ; retf ; near proc at 10h: inc bx ; ret
    let mut code = vec![0x40, 0xCB];
    code.resize(0x10, 0x90);
    code.extend_from_slice(&[0x43, 0xC3]);
    let mut m = mk(CpuModel::I80286, &code);
    assert_eq!(m.call_far(&mut (), CODE, 0, 100), Stop::Returned);
    assert_eq!(m.call_near(&mut (), CODE, 0x10, 100), Stop::Returned);
    assert_eq!((m.cpu.ax(), m.cpu.bx(), m.cpu.sp()), (1, 1, 0xFFFE));
    assert_eq!(m.call_depth(), 0);
}

#[test]
fn breakpoint_and_resume() {
    let mut m = mk(CpuModel::I80286, &[0x40, 0x40, 0x40, 0xF4]);
    m.add_breakpoint(CODE, 2);
    assert_eq!(m.run(&mut (), 100), Stop::Breakpoint { cs: CODE, ip: 2 });
    assert_eq!(m.cpu.ax(), 2);
    assert_eq!(m.run(&mut (), 100), Stop::Halted);
    assert_eq!(m.cpu.ax(), 3);
}

#[test]
fn instruction_limit() {
    let mut m = mk(CpuModel::I80286, &[0xEB, 0xFE]); // jmp $
    assert_eq!(m.run(&mut (), 1000), Stop::InstructionLimit);
    assert_eq!(m.instructions, 1000);
}

#[test]
fn native_hook_replaces_routine_and_stop_resumes() {
    // call 0010h ; hlt ; at 10h the original routine would do mov ax,1 ; ret
    let mut code = vec![0xE8, 0x0D, 0x00, 0xF4];
    code.resize(0x10, 0x90);
    code.extend_from_slice(&[0xB8, 1, 0, 0xC3]);
    struct H(u32);
    impl Hooks<FlatMemory, NullIo> for H {
        fn trap(&mut self, m: &mut M, _cs: u16, _ip: u16) -> HookAction {
            self.0 += 1;
            if self.0 == 1 {
                m.cpu.set_ax(0xBEEF);
                HookAction::Return(Return::Near)
            } else {
                HookAction::Stop(7)
            }
        }
    }
    let mut m = mk(CpuModel::I80286, &code);
    m.add_hook(CODE, 0x10);
    let mut h = H(0);
    assert_eq!(m.run(&mut h, 100), Stop::Halted);
    assert_eq!(m.cpu.ax(), 0xBEEF);
    // second time the hook stops; resuming runs the original code
    let mut m = mk(CpuModel::I80286, &code);
    m.add_hook(CODE, 0x10);
    h.0 = 1;
    assert_eq!(m.run(&mut h, 100), Stop::Host(7));
    assert_eq!(m.cpu.ip, 0x10);
    assert_eq!(m.run(&mut h, 100), Stop::Halted);
    assert_eq!(m.cpu.ax(), 1);
}

#[test]
fn busy_wait_skip_and_emulate() {
    // mov cx,1000 ; loop $ ; hlt
    let code = [0xB9, 0xE8, 0x03, 0xE2, 0xFE, 0xF4];
    let mut m = mk(CpuModel::I8086, &code);
    m.run(&mut (), 100);
    assert_eq!(m.cpu.cx(), 0);
    assert_eq!(m.instructions, 3);
    let skipped_cycles = m.cycles;
    struct E(u32);
    impl Hooks<FlatMemory, NullIo> for E {
        fn busy_wait(&mut self, _m: &mut M, _cs: u16, _ip: u16, n: u32) -> BusyWait {
            self.0 = n;
            BusyWait::Emulate
        }
    }
    let mut m = mk(CpuModel::I8086, &code);
    let mut e = E(0);
    m.run(&mut e, 10_000);
    assert_eq!(e.0, 1000);
    assert_eq!(m.cpu.cx(), 0);
    assert_eq!(m.instructions, 1002);
    assert_eq!(m.cycles, skipped_cycles, "skipped loops are charged the same cycles");
}

#[test]
fn a20_wrap() {
    let mut m = mk(CpuModel::I80286, &[0xF4]);
    m.write8(0, 0, 0xAA);
    assert_eq!(m.read8(0xFFFF, 0x10), 0xAA);
    m.set_a20(true);
    assert_eq!(m.read8(0xFFFF, 0x10), 0);
    m.write8(0xFFFF, 0x10, 0x55);
    assert_eq!(m.read8(0, 0), 0xAA);
}

#[test]
fn irq_wakes_hlt_and_trap_flag() {
    // handler at 1000:0100: inc bx ; iret ; main: sti ; hlt ; hlt
    let mut m = mk(CpuModel::I80286, &[0xFB, 0xF4, 0xF4]);
    m.write_bytes(CODE, 0x100, &[0x43, 0xCF]);
    m.write16(0, 8 * 4, 0x100);
    m.write16(0, 8 * 4 + 2, CODE);
    assert_eq!(m.run(&mut (), 100), Stop::Halted);
    assert!(m.is_halted());
    m.raise_irq(8);
    assert_eq!(m.run(&mut (), 100), Stop::Halted);
    assert_eq!(m.cpu.bx(), 1);
    assert_eq!(m.cpu.ip, 3);
    // TF: single-step trap after each instruction
    struct T(u32);
    impl Hooks<FlatMemory, NullIo> for T {
        fn interrupt(&mut self, _m: &mut M, v: u8) -> IntAction {
            if v == 1 {
                self.0 += 1;
                IntAction::Handled
            } else {
                IntAction::Chain
            }
        }
    }
    let mut m = mk(CpuModel::I80286, &[0x40, 0x40, 0xF4]);
    m.cpu.flags |= TF;
    let mut t = T(0);
    m.run(&mut t, 100);
    assert_eq!(t.0, 2);
}

#[test]
fn port_io_reaches_bus() {
    #[derive(Default)]
    struct Bus(Vec<(u16, u8)>);
    impl IoBus for Bus {
        fn in8(&mut self, p: u16) -> u8 {
            (p & 0xFF) as u8
        }
        fn out8(&mut self, p: u16, v: u8) {
            self.0.push((p, v))
        }
    }
    // mov dx,378h ; mov al,5Ah ; out dx,al ; inc dx ; in al,dx ; out 80h,al ; mov ax,1234h ; out dx,ax
    let code = [
        0xBA, 0x78, 0x03, 0xB0, 0x5A, 0xEE, 0x42, 0xEC, 0xE6, 0x80, 0xB8, 0x34, 0x12, 0xEF, 0xF4,
    ];
    let mut m = Machine::new(CpuModel::I8086, FlatMemory::new(), Bus::default());
    loader::load_raw(&mut m, CODE, 0, &code);
    m.cpu.set_cs(CODE);
    m.run(&mut (), 100);
    assert_eq!(m.io.0, vec![(0x378, 0x5A), (0x80, 0x79), (0x379, 0x34), (0x37A, 0x12)]);
}

// ---------------- loaders ----------------

#[test]
fn mz_loader_relocates() {
    // header (2 paragraphs) + code: mov ax,SEG data (reloc) ; mov ds,ax ; mov al,[0] ; hlt ; data paragraph
    let mut exe = vec![0u8; 32];
    let code = [
        0xB8, 0x01, 0x00, 0x8E, 0xD8, 0xA0, 0x00, 0x00, 0xF4, 0, 0, 0, 0, 0, 0, 0, 0x42,
    ];
    let total = 32 + code.len();
    exe[0..2].copy_from_slice(b"MZ");
    exe[2..4].copy_from_slice(&((total % 512) as u16).to_le_bytes());
    exe[4..6].copy_from_slice(&(total.div_ceil(512) as u16).to_le_bytes());
    exe[6..8].copy_from_slice(&1u16.to_le_bytes()); // 1 relocation
    exe[8..10].copy_from_slice(&2u16.to_le_bytes()); // header paragraphs
    exe[14..16].copy_from_slice(&0x0002u16.to_le_bytes()); // SS
    exe[16..18].copy_from_slice(&0x0100u16.to_le_bytes()); // SP
    exe[24..26].copy_from_slice(&28u16.to_le_bytes()); // reloc table offset
    exe[28..32].copy_from_slice(&[1, 0, 0, 0]); // fixup at 0000:0001
    exe.extend_from_slice(&code);
    let mut m = Machine::new(CpuModel::I8086, FlatMemory::new(), NullIo);
    let l = loader::load_mz(&mut m, &exe, 0x0800, b" /x").unwrap();
    assert_eq!((l.load_seg, l.cs, l.ip, l.ss, l.sp), (0x0810, 0x0810, 0, 0x0812, 0x100));
    assert_eq!(m.read8(0x0800, 0x80), 3);
    assert_eq!(m.run(&mut (), 100), Stop::Halted);
    assert_eq!(m.cpu.ds(), 0x0811);
    assert_eq!(m.cpu.al(), 0x42);
}

#[test]
fn com_loader() {
    let mut m = Machine::new(CpuModel::I8086, FlatMemory::new(), NullIo);
    // mov ax,[0080h]? simpler: mov al,[0080h] (tail length) ; hlt
    loader::load_com(&mut m, &[0xA0, 0x80, 0x00, 0xF4], 0x0700, b"AB").unwrap();
    assert_eq!(m.run(&mut (), 100), Stop::Halted);
    assert_eq!(m.cpu.al(), 2);
    assert_eq!(m.read16(0x0700, 0), 0x20CD);
}
