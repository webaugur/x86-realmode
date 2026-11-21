#![cfg(feature = "dos")]
//! INT 21h / BIOS subset (feature `dos`) running a tiny .COM program.

use x86_realmode::{dos, loader, CpuModel, FlatMemory, Hooks, IntAction, Machine, NullIo, Stop};

#[derive(Default)]
struct Console {
    out: Vec<u8>,
    keys: Vec<u8>,
}
impl dos::DosHost for Console {
    fn put_char(&mut self, c: u8) {
        self.out.push(c)
    }
    fn poll_key(&mut self) -> Option<u8> {
        (!self.keys.is_empty()).then(|| self.keys.remove(0))
    }
    fn peek_key(&mut self) -> Option<u8> {
        self.keys.first().copied()
    }
}
impl Hooks<FlatMemory, NullIo> for Console {
    fn interrupt(&mut self, m: &mut Machine<FlatMemory, NullIo>, v: u8) -> IntAction {
        match v {
            0x21 => dos::int21(m, self).unwrap_or(IntAction::Stop(0xBAD)),
            0x10 | 0x16 | 0x1A => dos::bios(m, self, v).unwrap_or(IntAction::Stop(0xBAD)),
            _ => IntAction::Chain,
        }
    }
}

#[test]
fn hello_com() {
    // mov dx,msg ; mov ah,9 ; int 21h ; mov ah,1 ; int 16h ; jz nokey ; mov ah,0 ; int 16h ;
    // mov dl,al ; mov ah,2 ; int 21h ; nokey: mov ax,4C03h ; int 21h ; msg db 'Hi$'
    let prog = [
        0xBA, 0x1C, 0x01, 0xB4, 0x09, 0xCD, 0x21, 0xB4, 0x01, 0xCD, 0x16, 0x74, 0x0A, 0xB4, 0x00, 0xCD, 0x16, 0x88,
        0xC2, 0xB4, 0x02, 0xCD, 0x21, 0xB8, 0x03, 0x4C, 0xCD, 0x21, b'H', b'i', b'$',
    ];
    assert_eq!(prog[0x1C], b'H');
    let mut m = Machine::new(CpuModel::I8086, FlatMemory::new(), NullIo);
    loader::load_com(&mut m, &prog, 0x0700, b"").unwrap();
    let mut c = Console {
        keys: vec![b'!'],
        ..Default::default()
    };
    assert_eq!(m.run(&mut c, 1000), Stop::Host(dos::DOS_EXIT | 3));
    assert_eq!(c.out, b"Hi!");
}
