"""Find instructions that address memory with a given displacement.

Usage: scan_disp.py DISP[,DISP...] [--write] [--fn LO:HI[,LO:HI...]] [--mn m1,m2] [--ctx] [--max N]
  --write  only instructions whose first operand holds the displacement
  --fn     only functions starting inside one of the hexadecimal ranges
  --mn     only these mnemonics (prefix match)
  --ctx    print the last two strings referenced just before the instruction
Code outside every unwind chunk (leaf functions) is scanned too and marked "leaf".
Read-only research tool for the pinned executable.
"""
import struct
import sys

from rex import Image


def main():
    args = sys.argv[1:]
    disps = [int(x, 16) for x in args[0].split(',')]
    write = '--write' in args
    ctx = '--ctx' in args
    ranges = []
    mns = None
    limit = 80
    for i, a in enumerate(args):
        if a == '--fn':
            ranges = [tuple(int(v, 16) for v in r.split(':')) for r in args[i + 1].split(',')]
        if a == '--mn':
            mns = tuple(args[i + 1].split(','))
        if a == '--max':
            limit = int(args[i + 1])
    im = Image()
    d = im.data
    n = 0
    for disp in disps:
        pat = struct.pack('<I', disp)
        tag = '+ 0x%x]' % disp if disp < 0x80000000 else '- 0x%x]' % (0x100000000 - disp)
        for name, sva, vsize, raw, rsize, chars in im.sections:
            if not chars & 0x20000000:
                continue
            o = d.find(pat, raw)
            while o != -1 and o < raw + rsize:
                va = im.base + sva + o - raw
                c = im.chunk(va)
                leaf = ''
                if c:
                    f = im.function(va)[0]
                else:
                    # A leaf function has no unwind entry: start after the last int3
                    # padding byte before the hit (may misalign; marked "leaf").
                    s = o
                    while s > max(raw, o - 0x800) and d[s - 1] != 0xcc:
                        s -= 1
                    f = va - (o - s)
                    c = (f, va + 16)
                    leaf = ' leaf'
                if True:
                    if not ranges or any(lo <= f < hi for lo, hi in ranges):
                        ins_list = list(im.dis(c[0], c[1]))
                        for k, (ins, note) in enumerate(ins_list):
                            if ins.address <= va < ins.address + ins.size:
                                s = ins.op_str
                                where = s.split(',')[0] if write else s
                                if tag in where and (mns is None or ins.mnemonic.startswith(mns)):
                                    extra = ''
                                    if ctx:
                                        strings = [nn.split('; "')[1] for _, nn in ins_list[max(0, k - 16):k] if '; "' in nn]
                                        extra = ' | ' + ' / '.join(strings[-2:])
                                    print('%#x fn %x%s %x: %s %s%s' % (disp, f, leaf, ins.address, ins.mnemonic, s, extra))
                                    n += 1
                                break
                o = d.find(pat, o + 1)
                if n >= limit:
                    return


if __name__ == '__main__':
    main()
