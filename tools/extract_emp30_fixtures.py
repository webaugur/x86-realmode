#!/usr/bin/env python3
"""Extract the small EMP-30 code fragments used by tests/emp30_fragment.rs.

Usage: extract_emp30_fixtures.py <EMP30LIB.DAT> <EMP30.EXE> [outdir]

Writes (default outdir tests/fixtures/emp30):
  t3_2.bin        library table 3 entry 2  (27C256 read loop, loaded at ALG:6100)
  t5_0.bin        library table 5 entry 0  (address-counter increment, loaded at ALG:4100)
  lpt_write.bin   EXE load image 0000:2007-203A (LPT_WRITE, copied by the EXE to ALG:1100)
  lpt_read.bin    EXE load image 0000:203B-20AB (LPT_READ,  copied by the EXE to ALG:2100)

The library index format is the one documented in the EMP-30 notes (emplib.py):
80000-byte header of 20000 little-endian u32 offsets, table t entry i at index t*1000+i,
each record running to the next larger offset.
"""
import bisect, os, struct, sys

lib_path, exe_path = sys.argv[1], sys.argv[2]
out = sys.argv[3] if len(sys.argv) > 3 else os.path.join(os.path.dirname(__file__), '..', 'tests', 'fixtures', 'emp30')
lib = open(lib_path, 'rb').read()
idx = struct.unpack('<20000I', lib[:80000])
offs = sorted(set(x for x in idx if x) | {len(lib)})

def rec(t, i):
    o = idx[t * 1000 + i]
    return lib[o:offs[bisect.bisect_right(offs, o)]]

exe = open(exe_path, 'rb').read()
assert exe[:2] == b'MZ'
hdr = struct.unpack('<H', exe[8:10])[0] * 16
img = exe[hdr:]
os.makedirs(out, exist_ok=True)
files = {
    't3_2.bin': rec(3, 2),
    't5_0.bin': rec(5, 0),
    'lpt_write.bin': img[0x2007:0x203B],
    'lpt_read.bin': img[0x203B:0x20AC],
}
for name, data in files.items():
    open(os.path.join(out, name), 'wb').write(data)
    print(f'{name}: {len(data)} bytes')
