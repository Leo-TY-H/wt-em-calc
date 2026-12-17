"""Run one routine of the pinned build and its counterpart in another build on the same inputs.

Usage: build_twin.py OTHER_EXE ADDR:OTHER_ADDR[,...] [CASES]
Every argument slot holds a value that is both a valid pointer and, in its low 32 bits, a
float near 1 (the blocks lie at 0x3f000000..), so no signature has to be assumed. The blocks
are filled with random plausible floats and small integers, the same for both builds. Blocks,
xmm0 and al are compared bit for bit afterwards. Differences are listed by block and offset.
"""
import collections
import random
import struct
import sys
from pathlib import Path

import unicorn as uc
import unicorn.x86_const as x

from rex import Image

BLOCKS = [0x3f000000 + 0x120000 * k for k in range(28)]   # floats 0.5 .. about 1.9; the first 20 are arguments
# Known structure inside the blocks, by pinned address: pointers (block, offset, target block)
# and small integers (block, offset, choices).
SHAPES = {
    0x14550e570: ([(0, 0x50, 20), (20, 0, 21), (20, 0x10, 22), (20, 0x50, 23)],
                  [(20, 8, range(5)), (20, 0x18, range(5)), (20, 0x58, range(5)), (0, 0x48, (0, 1, 2)), (0, 0x4c, (0, 1))]),
    0x14550f630: ([(0, 0x30, 20)], [(20, 0, range(5)), (0, 0, range(5)), (0, 4, range(5)), (0, 8, range(5)), (0, 12, range(5))]),
}
SIZE, STACK, STOP = 0x1000, 0x200000000, 0x210000000


class Build:
    def __init__(self, im):
        self.im, self.m, self.pages = im, uc.Uc(uc.UC_ARCH_X86, uc.UC_MODE_64), {}
        for b in BLOCKS: self.m.mem_map(b, SIZE)
        self.m.mem_map(STACK, 0x40000); self.m.mem_map(STOP, 0x1000)
        self.m.hook_add(uc.UC_HOOK_MEM_UNMAPPED, self.page)

    def page(self, m, access, address, size, value, _):
        p = address & ~0xfff
        if not self.im.section(p) or p in self.pages: return False
        data = b''.join(self.im.read(p + o, 0x40) or bytes(0x40) for o in range(0, 0x1000, 0x40))
        m.mem_map(p, 0x1000); m.mem_write(p, data); self.pages[p] = data
        return True

    def run(self, entry, blocks):
        m = self.m
        for p, data in self.pages.items():
            if self.im.section(p) == '.data': m.mem_write(p, data)
        for b, data in zip(BLOCKS, blocks): m.mem_write(b, data)
        sp = STACK + 0x30000
        m.mem_write(STACK, bytes(0x40000)); m.mem_write(sp, struct.pack('<Q', STOP))
        for k in range(16): m.mem_write(sp + 0x28 + 8 * k, struct.pack('<Q', BLOCKS[4 + k]))
        for r, b in zip((x.UC_X86_REG_RCX, x.UC_X86_REG_RDX, x.UC_X86_REG_R8, x.UC_X86_REG_R9), BLOCKS): m.reg_write(r, b)
        for k in range(16): m.reg_write(x.UC_X86_REG_XMM0 + k, BLOCKS[k] if k < 4 else 0)
        m.reg_write(x.UC_X86_REG_RAX, 0); m.reg_write(x.UC_X86_REG_RSP, sp); m.reg_write(x.UC_X86_REG_MXCSR, 0x1f80)
        try: m.emu_start(entry, STOP, count=2000000)
        except uc.UcError as e: return str(e), None, None
        return None, [bytes(m.mem_read(b, SIZE)) for b in BLOCKS], (m.reg_read(x.UC_X86_REG_XMM0) & 0xffffffff, m.reg_read(x.UC_X86_REG_AL))


def fill(rng):
    words = []
    for _ in range(SIZE // 4):
        kind = rng.random()
        if kind < 0.6: words.append(struct.pack('<f', rng.choice((-1, 1)) * 10 ** rng.uniform(-3, 3)))
        elif kind < 0.75: words.append(struct.pack('<i', rng.choice((0, 1, 2, 3))))
        elif kind < 0.85: words.append(bytes(rng.choice((0, 1)) for _ in range(4)))
        else: words.append(bytes(4))
    return b''.join(words)


def main():
    a, b = Build(Image()), Build(Image(Path(sys.argv[1])))
    cases = int(sys.argv[3]) if len(sys.argv) > 3 else 300
    for pair in sys.argv[2].split(','):
        p, q = (int(v, 16) for v in pair.split(':'))
        rng = random.Random(p); tally, where, changed = collections.Counter(), collections.Counter(), collections.Counter()
        faults = collections.Counter()
        for _ in range(cases):
            blocks = [bytearray(fill(rng)) for _ in BLOCKS]
            pointers, integers = SHAPES.get(p, ((), ()))
            for k, o, v in pointers: struct.pack_into('<Q', blocks[k], o, BLOCKS[v])
            for k, o, v in integers: struct.pack_into('<I', blocks[k], o, rng.choice(list(v)))
            blocks = [bytes(v) for v in blocks]
            ea, ma, ra = a.run(p, blocks); eb, mb, rb = b.run(q, blocks)
            if ea or eb: 
                tally['fault in both' if ea and eb else 'fault in one'] += 1
                if ea: faults['%x' % a.m.reg_read(x.UC_X86_REG_RIP)] += 1
                continue
            diff = [(k, o) for k in range(len(BLOCKS)) for o in range(0, SIZE, 4) if ma[k][o:o + 4] != mb[k][o:o + 4]]
            for k in range(len(BLOCKS)):
                for o in range(0, SIZE, 4):
                    if ma[k][o:o + 4] != blocks[k][o:o + 4]: changed[k, o] += 1
            tally['equal' if not diff and ra == rb else 'different'] += 1
            for d in diff: where[d] += 1
        print('%x / %x: %s; %d words written' % (p, q, dict(tally), len(changed)), where.most_common(6), 'faults at', faults.most_common(4))


if __name__ == '__main__':
    main()