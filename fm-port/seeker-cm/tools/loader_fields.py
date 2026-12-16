"""Key names of the launcher parameter block: every store into it inside the loaders, with
the configuration key read just before. Usage: loader_fields.py FUNCTION[,FUNCTION] OFFSET[,OFFSET]"""
import re, struct, sys
from rex import Image
im = Image()
def text(va):
    raw = im.read(va, 60) or b''
    s = raw.split(b'\0')[0]
    return s.decode() if 2 < len(s) < 60 and all(32 <= c < 127 for c in s) else None
want = {int(v, 16) for v in sys.argv[2].split(',')}
for fn in sys.argv[1].split(','):
    lo, hi, _ = im.chunk(int(fn, 16))
    data = im.read(lo, hi - lo)
    keys, at = [], lo
    for i in im.md.disasm(data, lo):
        if i.mnemonic == 'lea' and 'rip' in i.op_str:
            m = re.search(r'rip ([+-]) 0x([0-9a-f]+)', i.op_str)
            if m:
                s = text(i.address + i.size + (int(m.group(2), 16) if m.group(1) == '+' else -int(m.group(2), 16)))
                if s: keys.append((i.address, s))
        m = re.match(r'(?:\w+ ptr )?\[(r\w+)(?: \+ r\w+(?:\*\d)?)? \+ 0x([0-9a-f]+)\], (.+)', i.op_str)
        if m and i.mnemonic.startswith('mov') and m.group(1) not in ('rsp', 'rbp') and int(m.group(2), 16) in want:
            near = [s for a, s in keys if i.address - a < 260][-2:]
            print('%x +%s %s <- %s   key %s' % (i.address, m.group(2), m.group(1), m.group(3), near))
