"""Find a function of the pinned build in another build and list what changed.

Usage: build_match.py OTHER_EXE ADDR[,ADDR...] [--diff]
Functions are compared as instruction texts with code and data addresses removed, so a
moved but unchanged routine matches fully. Structure offsets are kept: a changed layout shows.
"""
import difflib
import re
import struct
import sys
from pathlib import Path

from rex import Image


def functions(im):
    name, va, vs, raw, rs, _ = next(s for s in im.sections if s[0] == '.pdata')
    data = im.data[raw:raw + min(vs, rs)]
    out = []
    for i in range(0, len(data) - 11, 12):
        a, b, _u = struct.unpack_from('<III', data, i)
        if a: out.append((im.base + a, im.base + b))
    return out


def normal(im, lo, hi):
    out = []
    for i in im.md.disasm(im.read(lo, hi - lo), lo):
        text = re.sub(r'rip [+-] 0x[0-9a-f]+', 'rip', i.op_str)
        if i.mnemonic.startswith(('j', 'call')) and text.startswith('0x'): text = ''
        if i.mnemonic != 'nop' and i.mnemonic != 'int3': out.append(i.mnemonic + ' ' + text)
    return out


def shape(texts):
    return [t.split(' ')[0] for t in texts]


def main():
    a, b = Image(), Image(Path(sys.argv[1]))
    other = functions(b)
    for address in (int(v, 16) for v in sys.argv[2].split(',')):
        lo, hi = a.function(address)
        mine = normal(a, lo, hi); want = shape(mine)
        best = []
        for s, e in other:
            if not 0.8 * (hi - lo) <= e - s <= 1.25 * (hi - lo): continue
            theirs = normal(b, s, e)
            head = difflib.SequenceMatcher(None, want[:60], shape(theirs[:60]), autojunk=False).ratio()
            if head > 0.55: best.append((head, s, e, theirs))
        best.sort(key=lambda t: -t[0])
        scored = sorted(((difflib.SequenceMatcher(None, mine, t, autojunk=False).ratio(), s, e, t) for _, s, e, t in best[:12]), key=lambda t: -t[0])
        if not scored:
            print('%x: %d instructions, no candidate' % (address, len(mine))); continue
        r, s, e, theirs = scored[0]
        print('%x: %d instructions -> %x: %d, %s%s' % (address, len(mine), s, len(theirs), 'IDENTICAL' if mine == theirs else 'similarity %.4f' % r,
                                                       ', next %.2f' % scored[1][0] if len(scored) > 1 else ''))
        if mine != theirs and '--diff' in sys.argv:
            for line in difflib.unified_diff(theirs, mine, 'other', 'pinned', n=1, lineterm=''): print('   ', line)


if __name__ == '__main__':
    main()