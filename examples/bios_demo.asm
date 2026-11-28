; examples/bios_demo.asm -- assemble with: nasm -f bin bios_demo.asm -o bios_demo.com
; 8086 COM program: prints the COM1 base from the BDA and the INT 11h equipment word via INT 10h.
org 100h
  xor ax,ax
  mov es,ax
  mov bx,[es:0400h]
  mov si,msg
  call puts
  mov dx,4
h:
  mov cl,4
  rol bx,cl
  mov al,bl
  and al,0Fh
  add al,'0'
  cmp al,'9'
  jbe d
  add al,7
d:
  mov ah,0Eh
  int 10h
  dec dx
  jnz h
  mov si,crlf
  call puts
  int 11h
  mov bx,ax
  mov si,eq
  call puts
  mov dx,4
h2:
  mov cl,4
  rol bx,cl
  mov al,bl
  and al,0Fh
  add al,'0'
  cmp al,'9'
  jbe d2
  add al,7
d2:
  mov ah,0Eh
  int 10h
  dec dx
  jnz h2
  mov si,crlf
  call puts
  int 20h
puts:
  lodsb
  test al,al
  jz pe
  mov ah,0Eh
  int 10h
  jmp puts
pe:
  ret
msg db 'COM1 base from BDA 0040:0000 = ',0
eq  db 'Equipment word (INT 11h)     = ',0
crlf db 13,10,0
