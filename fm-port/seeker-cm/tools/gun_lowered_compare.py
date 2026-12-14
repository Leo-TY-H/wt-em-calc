"""Compare the lowered gun update with the emulated original on one memory dump.

Usage: gun_lowered_compare.py DUMP_DIR
Reads final_original.bin / calls_original.txt (tools/gun_explore.py --dump) and
final_lowered.bin / calls_lowered.txt (core/gun_lowered_check). Every region must be equal
byte for byte and the two call lists identical.
"""
import struct
import sys
from pathlib import Path


def regions(path):
    raw = path.read_bytes()
    count = struct.unpack_from('<I', raw, 0)[0]
    at = 4
    out = []
    for _ in range(count):
        base, size, _w = struct.unpack_from('<QQI', raw, at)
        at += 20
        out.append((base, raw[at:at + size]))
        at += size
    return out


def main():
    d = Path(sys.argv[1])
    a, b = regions(d / 'final_original.bin'), regions(d / 'final_lowered.bin')
    bad = 0
    if len(a) != len(b):
        print('region count differs'); bad += 1
    for (base, x), (base2, y) in zip(a, b):
        if base != base2 or len(x) != len(y):
            print('region mismatch %x %x' % (base, base2)); bad += 1; continue
        diff = [i for i in range(len(x)) if x[i] != y[i]]
        if diff:
            bad += 1
            print('region %x: %d bytes differ, first at +%x: original %s lowered %s' % (base, len(diff), diff[0], x[diff[0]:diff[0] + 8].hex(), y[diff[0]:diff[0] + 8].hex()))
    ca = (d / 'calls_original.txt').read_text().splitlines()
    cb = (d / 'calls_lowered.txt').read_text().splitlines()
    if ca != cb:
        bad += 1
        n = next((i for i in range(min(len(ca), len(cb))) if ca[i] != cb[i]), min(len(ca), len(cb)))
        print('call lists differ at entry %d: original %s lowered %s (%d / %d entries)' % (n, ca[n:n + 1], cb[n:n + 1], len(ca), len(cb)))
    print('%s: %d regions, %d calls, %d differences' % ('EQUAL' if not bad else 'DIFFERENT', len(a), len(ca), bad))
    return 1 if bad else 0


if __name__ == '__main__':
    raise SystemExit(main())
