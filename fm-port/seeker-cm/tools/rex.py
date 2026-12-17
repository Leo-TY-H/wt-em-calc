"""Read-only explorer for the pinned game executable (research tool).

Subcommands:
  dis ADDR [END]     disassemble the unwind-described function holding ADDR
  fn ADDR            print the function bounds holding ADDR
  xref ADDR          list code references (call/jmp rel32, rip-relative) to ADDR
  str ADDR           print the C string at ADDR
  find TEXT          find a string in the image and list its address(es)
  q ADDR [N]         dump N qwords (vtable style) at ADDR
  f ADDR [N]         dump N floats at ADDR
  calls ADDR         list direct call targets of the function holding ADDR

All addresses are hexadecimal virtual addresses. Nothing is written.
"""
import bisect
import hashlib
import struct
import sys
from pathlib import Path

import numpy as np
from capstone import Cs, CS_ARCH_X86, CS_MODE_64
from capstone import x86_const as X

# The installed game moves on (2.63.0.13 since 2026-12-16); this is the pinned copy.
BINARY = Path(__file__).resolve().parents[3] / 'references' / 'native' / 'aces-2.61.0.69.exe'
BINARY_SHA256 = 'fe6c093ce4133d98aaf93c89ce9f0643d3b57f862ecbe26bc5cb834725f821d6'


class Image:
    def __init__(self, path=BINARY, check=False):
        self.data = Path(path).read_bytes()
        if check and hashlib.sha256(self.data).hexdigest() != BINARY_SHA256:
            raise ValueError('executable differs from the pinned build')
        d = self.data
        pe = struct.unpack_from('<I', d, 0x3c)[0]
        nsec = struct.unpack_from('<H', d, pe + 6)[0]
        opt = pe + 24
        optsize = struct.unpack_from('<H', d, pe + 20)[0]
        self.base = struct.unpack_from('<Q', d, opt + 24)[0]
        dirs = opt + 112
        exc_rva, exc_size = struct.unpack_from('<II', d, dirs + 3 * 8)
        self.sections = []
        s = opt + optsize
        for i in range(nsec):
            name = d[s:s + 8].rstrip(b'\0').decode('latin1')
            vsize, va, rsize, raw = struct.unpack_from('<IIII', d, s + 8)
            chars = struct.unpack_from('<I', d, s + 36)[0]
            self.sections.append((name, va, vsize, raw, rsize, chars))
            s += 40
        off = self.off(self.base + exc_rva)
        n = exc_size // 12
        tab = np.frombuffer(d, dtype='<u4', count=n * 3, offset=off).reshape(n, 3)
        self.fn_start = tab[:, 0].astype(np.int64)
        self.fn_end = tab[:, 1].astype(np.int64)
        self.fn_unwind = tab[:, 2].astype(np.int64)
        self.md = Cs(CS_ARCH_X86, CS_MODE_64)
        self.md.detail = True

    def off(self, va):
        rva = va - self.base
        for name, sva, vsize, raw, rsize, chars in self.sections:
            if sva <= rva < sva + max(vsize, rsize):
                if rva - sva >= rsize:
                    return None
                return raw + rva - sva
        return None

    def read(self, va, n):
        o = self.off(va)
        if o is None:
            return None
        return self.data[o:o + n]

    def section(self, va):
        rva = va - self.base
        for name, sva, vsize, raw, rsize, chars in self.sections:
            if sva <= rva < sva + max(vsize, rsize):
                return name
        return None

    def chunk(self, va):
        """pdata chunk containing va: (start, end, index)"""
        rva = va - self.base
        i = bisect.bisect_right(self.fn_start, rva) - 1
        if i < 0 or rva >= self.fn_end[i]:
            return None
        return self.base + int(self.fn_start[i]), self.base + int(self.fn_end[i]), i

    def chain_parent(self, i):
        """follow UNW_FLAG_CHAININFO to the primary entry index"""
        seen = 0
        while seen < 16:
            uo = self.off(self.base + int(self.fn_unwind[i]))
            if uo is None:
                return i
            b0, prolog, codes, frame = struct.unpack_from('<BBBB', self.data, uo)
            if not (b0 >> 3) & 4:
                return i
            co = uo + 4 + ((codes + 1) & ~1) * 2
            pstart = struct.unpack_from('<I', self.data, co)[0]
            j = bisect.bisect_right(self.fn_start, pstart) - 1
            if j < 0 or j == i:
                return i
            i = j
            seen += 1
        return i

    def function(self, va):
        c = self.chunk(va)
        if not c:
            return None
        p = self.chain_parent(c[2])
        return self.base + int(self.fn_start[p]), self.base + int(self.fn_end[p])

    def cstr(self, va, limit=200):
        b = self.read(va, limit)
        if not b:
            return None
        e = b.find(b'\0')
        if e <= 0:
            return None
        s = b[:e]
        if all(32 <= c < 127 or c in (9, 10, 13) for c in s):
            return s.decode('latin1')
        return None

    def annotate(self, va):
        sec = self.section(va)
        if sec is None:
            return ''
        if sec == '.text':
            return ''
        s = self.cstr(va)
        if s and len(s) >= 3:
            return ' ; "%s"' % s[:80]
        b = self.read(va, 8)
        if b and len(b) == 8:
            f = struct.unpack('<f', b[:4])[0]
            i = struct.unpack('<I', b[:4])[0]
            q = struct.unpack('<Q', b)[0]
            dd = struct.unpack('<d', b)[0]
            out = ' ; [%s] u32=%#x' % (sec, i)
            if i and 1e-9 < abs(f) < 1e12:
                out += ' f=%.9g' % f
            if q >> 32 and 1e-9 < abs(dd) < 1e12:
                out += ' d=%.12g' % dd
            if self.base <= q < self.base + 0x10000000:
                out += ' ptr=%x' % q
            return out
        return ' ; [%s]' % sec

    def dis(self, start, end):
        code = self.read(start, end - start)
        for ins in self.md.disasm(code, start):
            note = ''
            for op in ins.operands:
                if op.type == X.X86_OP_MEM and op.mem.base == X.X86_REG_RIP:
                    t = ins.address + ins.size + op.mem.disp
                    note += ' ; ->%x' % t + self.annotate(t)
                elif op.type == X.X86_OP_IMM and ins.group(X.X86_GRP_CALL):
                    pass
            yield ins, note


def cmd_dis(im, args):
    a = int(args[0], 16)
    if len(args) > 1:
        s, e = a, int(args[1], 16)
    else:
        s, e = im.function(a)
        c = im.chunk(a)
        if c and (c[0], c[1]) != (s, e):
            print('; note: %x is in chained chunk %x..%x of function %x' % (a, c[0], c[1], s))
            s, e = c[0], c[1]
    print('; %x..%x' % (s, e))
    for ins, note in im.dis(s, e):
        print('%x: %-8s %s%s' % (ins.address, ins.mnemonic, ins.op_str, note))


def cmd_fn(im, args):
    a = int(args[0], 16)
    print('%x..%x' % im.function(a), 'chunk %x..%x' % im.chunk(a)[:2])


def text_ranges(im):
    for name, sva, vsize, raw, rsize, chars in im.sections:
        if chars & 0x20000000:
            yield im.base + sva, raw, min(vsize, rsize)


def cmd_xref(im, args):
    t = int(args[0], 16)
    out = []
    for va, raw, size in text_ranges(im):
        buf = np.frombuffer(im.data, dtype=np.uint8, count=size, offset=raw)
        d32 = np.lib.stride_tricks.sliding_window_view(buf, 4).view('<i4')[:, 0].astype(np.int64)
        pos = np.arange(d32.shape[0], dtype=np.int64) + va
        for extra in (0, 1, 2, 4):
            hit = np.nonzero(pos + 4 + extra + d32 == t)[0]
            for h in hit:
                out.append((int(pos[h]), extra))
    seen = set()
    for p, extra in sorted(out):
        f = im.function(p)
        if not f:
            continue
        c = im.chunk(p)
        # verify by disassembling the chunk and matching an instruction that holds the displacement
        for ins, note in im.dis(c[0], c[1]):
            if ins.address <= p < ins.address + ins.size:
                ok = ('%x' % t) in note or (ins.op_str.endswith('0x%x' % t))
                if ok and ins.address not in seen:
                    seen.add(ins.address)
                    print('%x (fn %x): %s %s' % (ins.address, f[0], ins.mnemonic, ins.op_str))
                break
    # data references (absolute pointers)
    pat = struct.pack('<Q', t)
    o = im.data.find(pat)
    while o != -1:
        for name, sva, vsize, raw, rsize, chars in im.sections:
            if raw <= o < raw + rsize:
                print('data %x [%s]' % (im.base + sva + o - raw, name))
        o = im.data.find(pat, o + 1)


def multi_xref(im, targets):
    """one pass over the code for rip-relative references to any of the targets"""
    tset = np.array(sorted(targets), dtype=np.int64)
    found = {}
    for va, raw, size in text_ranges(im):
        buf = np.frombuffer(im.data, dtype=np.uint8, count=size, offset=raw)
        d32 = np.lib.stride_tricks.sliding_window_view(buf, 4).view('<i4')[:, 0].astype(np.int64)
        pos = np.arange(d32.shape[0], dtype=np.int64) + va
        for extra in (0, 1, 4):
            t = pos + 4 + extra + d32
            hit = np.nonzero(np.isin(t, tset))[0]
            for h in hit:
                p = int(pos[h])
                c = im.chunk(p)
                if not c:
                    continue
                for ins, note in im.dis(c[0], c[1]):
                    if ins.address <= p < ins.address + ins.size:
                        if ('->%x' % int(t[h])) in note or ins.op_str.endswith('0x%x' % int(t[h])):
                            found.setdefault(int(t[h]), set()).add((ins.address, im.function(p)[0], ins.mnemonic + ' ' + ins.op_str))
                        break
    return found


def cmd_vtbase(im, args):
    """vtbase ADDR [BACK]: which addresses at or below a vtable slot are referenced by code"""
    a = int(args[0], 16)
    back = int(args[1], 16) if len(args) > 1 else 0x400
    found = multi_xref(im, [a - 8 * i for i in range(back // 8 + 1)])
    for t in sorted(found):
        print('%x (slot %#x for %x):' % (t, a - t, a))
        for addr, fn, text in sorted(found[t])[:6]:
            print('   %x (fn %x): %s' % (addr, fn, text))


def cmd_mxref(im, args):
    found = multi_xref(im, [int(x, 16) for x in args])
    for t in sorted(found):
        print('%x:' % t)
        for addr, fn, text in sorted(found[t])[:40]:
            print('   %x (fn %x): %s' % (addr, fn, text))


def cmd_str(im, args):
    print(repr(im.cstr(int(args[0], 16), 1000)))


def cmd_find(im, args):
    needle = args[0].encode('latin1')
    exact = len(args) > 1 and args[1] == 'exact'
    o = im.data.find(needle)
    n = 0
    while o != -1 and n < 60:
        for name, sva, vsize, raw, rsize, chars in im.sections:
            if raw <= o < raw + rsize:
                va = im.base + sva + o - raw
                # back up to string start
                s = o
                while s > raw and 32 <= im.data[s - 1] < 127:
                    s -= 1
                full = im.cstr(im.base + sva + s - raw, 300)
                if not exact or (full == args[0]):
                    print('%x [%s] start %x %r' % (va, name, im.base + sva + s - raw, full))
                    n += 1
        o = im.data.find(needle, o + 1)


def cmd_q(im, args):
    a = int(args[0], 16)
    n = int(args[1]) if len(args) > 1 else 16
    for i in range(n):
        b = im.read(a + 8 * i, 8)
        q = struct.unpack('<Q', b)[0]
        print('%x +%03x: %016x%s' % (a + 8 * i, 8 * i, q, im.annotate(q) if im.section(q) not in (None, '.text') else ''))


def cmd_f(im, args):
    a = int(args[0], 16)
    n = int(args[1]) if len(args) > 1 else 8
    for i in range(n):
        b = im.read(a + 4 * i, 4)
        print('%x: %08x %.9g %d' % (a + 4 * i, struct.unpack('<I', b)[0], struct.unpack('<f', b)[0], struct.unpack('<i', b)[0]))


def cmd_calls(im, args):
    a = int(args[0], 16)
    s, e = im.function(a)
    for ins, note in im.dis(s, e):
        if ins.mnemonic in ('call', 'jmp') and ins.operands and ins.operands[0].type == X.X86_OP_IMM:
            t = ins.operands[0].imm
            if ins.mnemonic == 'jmp' and s <= t < e:
                continue
            print('%x: %s %x' % (ins.address, ins.mnemonic, t))
        elif ins.mnemonic == 'call':
            print('%x: call %s%s' % (ins.address, ins.op_str, note))


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        return 2
    im = Image()
    cmds = {'dis': cmd_dis, 'fn': cmd_fn, 'xref': cmd_xref, 'str': cmd_str, 'find': cmd_find, 'q': cmd_q, 'f': cmd_f, 'calls': cmd_calls, 'vtbase': cmd_vtbase, 'mxref': cmd_mxref}
    cmds[sys.argv[1]](im, sys.argv[2:])
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
