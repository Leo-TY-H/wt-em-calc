"""List, from a decompiled constructor, every store to param_1 as (byte offset, width, value)."""
import re, sys
t = open(sys.argv[1]).read()
rows = []
for line in t.splitlines():
    s = line.strip()
    m = re.match(r'\*\((undefined(\d*)|[a-z ]+\*?) \*\)\(\(longlong\)param_1 \+ (0x[0-9a-f]+|\d+)\) = (.*);', s)
    w = None
    if m:
        w = {'': 1, '1': 1, '2': 2, '4': 4, '8': 8}.get(m.group(2) or '', 8); off = int(m.group(3), 0); val = m.group(4)
    else:
        m = re.match(r'\*\((undefined(\d*)|[a-z ]+\*?) \*\)\(param_1 \+ (0x[0-9a-f]+|\d+)\) = (.*);', s)
        if m:
            w = {'': 1, '1': 1, '2': 2, '4': 4, '8': 8}.get(m.group(2) or '', 8); off = int(m.group(3), 0) * 8; val = m.group(4)
        else:
            m = re.match(r'param_1\[(0x[0-9a-f]+|\d+)\] = (.*);', s)
            if m: w = 8; off = int(m.group(1), 0) * 8; val = m.group(2)
            else:
                m = re.match(r'\*\(undefined \(\*\) \[(\d+)\]\)\(\(longlong\)param_1 \+ (0x[0-9a-f]+)\) = (.*);', s)
                if m: w = int(m.group(1)); off = int(m.group(2), 0); val = m.group(3)
                else:
                    m = re.match(r'\*\(undefined \(\*\) \[(\d+)\]\)\(param_1 \+ (0x[0-9a-f]+|\d+)\) = (.*);', s)
                    if m: w = int(m.group(1)); off = int(m.group(2), 0) * 8; val = m.group(3)
    if w: rows.append((off, w, val))
lo, hi = int(sys.argv[2], 16), int(sys.argv[3], 16)
for off, w, val in sorted(rows):
    if lo <= off < hi: print('+%03x w%-2d %s' % (off, w, val[:60]))
