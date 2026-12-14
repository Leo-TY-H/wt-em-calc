"""Listing of the instructions a coverage file (gun_explore.py --cover) saw executed.

Usage: gun_listing.py COVER.json FUNCTION_START [OUT]
Prints the executed instructions of one routine in address order. A conditional jump is
marked with the outcomes seen over all merged runs (T taken, N not taken); a gap line
says how many bytes of the routine between two executed instructions never ran.
"""
import json
import sys

from rex import Image


def main():
    cover = json.load(open(sys.argv[1]))
    start = int(sys.argv[2], 16)
    im = Image()
    lo, hi, _ = im.chunk(start)
    seen = sorted(int(v, 16) for v in cover['instructions'] if lo <= int(v, 16) < hi)
    out = []
    previous_end = None
    for address in seen:
        ins = next(im.md.disasm(im.read(address, 16), address))
        if previous_end is not None and address != previous_end:
            out.append('    .. %d bytes not executed' % (address - previous_end))
        mark = cover['branches'].get(hex(address), '')
        note = im.annotate(address) if hasattr(im, 'annotate') else ''
        text = '%x: %-8s %s' % (address, ins.mnemonic, ins.op_str)
        if mark:
            text += '   [%s]' % mark
        for op in ins.operands:
            if op.type == 3 and op.mem.base == 41:  # rip-relative operand
                target = address + ins.size + op.mem.disp
                data = im.read(target, 8)
                if data:
                    import struct
                    u = struct.unpack('<I', data[:4])[0]
                    text += '   ; ->%x u32=%#x f=%.9g' % (target, u, struct.unpack('<f', data[:4])[0])
                else:
                    text += '   ; ->%x' % target
        out.append(text)
        previous_end = address + ins.size
    text = '\n'.join(out) + '\n'
    if len(sys.argv) > 3:
        open(sys.argv[3], 'w', encoding='utf-8', newline='\n').write(text)
        print('%x: %d executed instructions -> %s' % (start, len(seen), sys.argv[3]))
    else:
        sys.stdout.write(text)


if __name__ == '__main__':
    main()
