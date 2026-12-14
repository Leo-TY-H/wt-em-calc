"""Run routines of the pinned game executable in an emulator (research tool).

The executable is read from disk and mapped lazily into a private Unicorn
instance; no game process is touched. Used to check a reading of the launcher
radar code against the original instructions.

    emu = Emu()
    rax, xmm0 = emu.call(0x146c6f868, floats=[1.0, 2.0])

Integer arguments follow the Windows x64 convention (rcx, rdx, r8, r9, then the
stack); a float argument takes the slot of its position. `Emu.stub(fn)` returns
an address which, when called by emulated code, runs the Python function.
"""
import struct

from unicorn import Uc, UcError, UC_ARCH_X86, UC_MODE_64, UC_HOOK_CODE, UC_HOOK_MEM_UNMAPPED, UC_PROT_ALL
from unicorn import x86_const as X

from rex import Image

PAGE = 0x1000
STACK = 0x7ffd00000000
STACK_SIZE = 0x400000
HEAP = 0x600000000000
HEAP_SIZE = 0x4000000
STUBS = 0x610000000000
STOP = 0x620000000000
TEB = 0x630000000000

INT_REGS = (X.UC_X86_REG_RCX, X.UC_X86_REG_RDX, X.UC_X86_REG_R8, X.UC_X86_REG_R9)
XMM = (X.UC_X86_REG_XMM0, X.UC_X86_REG_XMM1, X.UC_X86_REG_XMM2, X.UC_X86_REG_XMM3)


def f2u(v):
    return struct.unpack('<I', struct.pack('<f', v))[0]


def u2f(v):
    return struct.unpack('<f', struct.pack('<I', v & 0xffffffff))[0]


class Emu:
    def __init__(self, image=None):
        self.im = image or Image(check=True)
        self.lo = self.im.base
        self.hi = self.im.base + max(va + max(vs, rs) for _, va, vs, _, rs, _ in self.im.sections)
        self.m = Uc(UC_ARCH_X86, UC_MODE_64)
        try:
            self.m.ctl_set_cpu_model(X.UC_CPU_X86_HASWELL)
        except Exception:
            pass
        self.mapped = set()
        self.m.mem_map(STACK, STACK_SIZE, UC_PROT_ALL)
        self.m.mem_map(HEAP, HEAP_SIZE, UC_PROT_ALL)
        self.m.mem_map(STUBS, PAGE * 16, UC_PROT_ALL)
        self.m.mem_map(STOP, PAGE, UC_PROT_ALL)
        self.m.mem_map(TEB, PAGE * 16, UC_PROT_ALL)
        self.m.mem_write(STOP, b'\xf4' * 16)
        self.m.mem_write(STUBS, b'\xc3' * (PAGE * 16))
        # thread block: gs:[0x58] -> slot array -> block whose +4 word passes every
        # "static already initialised" test
        self.m.mem_write(TEB + 0x58, struct.pack('<Q', TEB + 0x1000))
        self.m.mem_write(TEB + 0x1000, struct.pack('<Q', TEB + 0x2000) * 256)
        self.m.mem_write(TEB + 0x2000, struct.pack('<II', 0, 0x7fffffff))
        self.m.reg_write(X.UC_X86_REG_GS_BASE, TEB)
        self.heap = HEAP
        self.stubs = {}
        self.cells = {}
        self.next_stub = STUBS
        self.trace = None
        self.m.hook_add(UC_HOOK_MEM_UNMAPPED, self._unmapped)
        self.m.hook_add(UC_HOOK_CODE, self._stub_hook, begin=STUBS, end=STUBS + PAGE * 16)

    # ---- memory -------------------------------------------------------
    def _map_page(self, page):
        if page in self.mapped:
            return
        self.m.mem_map(page, PAGE, UC_PROT_ALL)
        buf = bytearray(PAGE)
        for _, va, vs, raw, rs, _ in self.im.sections:
            s = self.im.base + va
            lo, hi = max(page, s), min(page + PAGE, s + rs)
            if lo < hi:
                buf[lo - page:hi - page] = self.im.data[raw + (lo - s):raw + (hi - s)]
        self.m.mem_write(page, bytes(buf))
        self.mapped.add(page)

    def _unmapped(self, m, access, address, size, value, _):
        if self.lo <= address < self.hi:
            for page in range(address & ~(PAGE - 1), ((address + max(size, 1) - 1) & ~(PAGE - 1)) + PAGE, PAGE):
                self._map_page(page)
            return True
        return False

    def touch(self, address, size=1):
        for page in range(address & ~(PAGE - 1), ((address + size - 1) & ~(PAGE - 1)) + PAGE, PAGE):
            if self.lo <= page < self.hi:
                self._map_page(page)

    def alloc(self, size, fill=0):
        size = (size + 0x3f) & ~0x3f
        a = self.heap
        self.heap += size + 0x40
        if self.heap > HEAP + HEAP_SIZE:
            raise MemoryError('emulator arena exhausted')
        self.m.mem_write(a, bytes([fill]) * size)
        return a

    def reset_heap(self):
        """Forget every allocation and every stub (objects are rebuilt per case)."""
        self.heap = HEAP
        self.stubs = {}
        self.next_stub = STUBS

    def write(self, a, data):
        self.touch(a, len(data))
        self.m.mem_write(a, bytes(data))

    def read(self, a, n):
        self.touch(a, n)
        return bytes(self.m.mem_read(a, n))

    def wf(self, a, *vals):
        self.write(a, struct.pack('<%df' % len(vals), *vals))

    def rf(self, a, n=1):
        v = struct.unpack('<%df' % n, self.read(a, 4 * n))
        return v[0] if n == 1 else list(v)

    def wd(self, a, *vals):
        self.write(a, struct.pack('<%dd' % len(vals), *vals))

    def wu(self, a, *vals):
        self.write(a, struct.pack('<%dI' % len(vals), *[v & 0xffffffff for v in vals]))

    def ru(self, a, n=1):
        v = struct.unpack('<%dI' % n, self.read(a, 4 * n))
        return v[0] if n == 1 else list(v)

    def wq(self, a, *vals):
        self.write(a, struct.pack('<%dQ' % len(vals), *[v & 0xffffffffffffffff for v in vals]))

    def rq(self, a):
        return struct.unpack('<Q', self.read(a, 8))[0]

    def wb(self, a, *vals):
        self.write(a, bytes(v & 0xff for v in vals))

    def rb(self, a):
        return self.read(a, 1)[0]

    # ---- stubs --------------------------------------------------------
    def stub(self, fn):
        a = self.next_stub
        if a + 16 > STUBS + PAGE * 16:
            raise MemoryError('emulator stub area exhausted')
        self.next_stub += 16
        self.stubs[a] = fn
        return a

    def _stub_hook(self, m, address, size, _):
        fn = self.stubs.get(address)
        if fn is not None:
            r = fn(self)
            if r is not None:
                m.reg_write(X.UC_X86_REG_RAX, r & 0xffffffffffffffff)

    def arg(self, i):
        """Integer argument i of the stub being executed."""
        if i < 4:
            return self.m.reg_read(INT_REGS[i])
        return self.rq(self.m.reg_read(X.UC_X86_REG_RSP) + 8 + 8 * i)

    def farg(self, i):
        if i < 4:
            return u2f(self.m.reg_read(XMM[i]))
        return u2f(self.rq(self.m.reg_read(X.UC_X86_REG_RSP) + 8 + 8 * i))

    def set_xmm0(self, v):
        self.m.reg_write(X.UC_X86_REG_XMM0, f2u(v))

    def vtable(self, methods, size=0x40):
        """Object whose virtual `offset` runs the given Python function."""
        vt = self.alloc(8 * size)
        default = self.stub(lambda e: 0)
        self.wq(vt, *([default] * size))
        for off, fn in methods.items():
            self.wq(vt + off, self.stub(fn))
        obj = self.alloc(0x40)
        self.wq(obj, vt)
        return obj

    def answer_with_byte(self, addr):
        """Replace the routine at addr by one that returns a byte kept in a data cell.

        Returns the cell's address. The code is written once: rewriting code that has
        already run is not reliable in the emulator, changing the cell is.
        """
        cell = self.cells.get(addr)
        if cell is None:
            cell = TEB + 0x3000 + 8 * len(self.cells)
            self.cells[addr] = cell
            self.write(addr, b'\x48\xb8' + struct.pack('<Q', cell) + b'\x8a\x00\xc3')
        return cell

    # ---- calls --------------------------------------------------------
    def call(self, addr, args=(), floats=None, limit=20_000_000):
        """args: list whose entries are ints, or ('f', value) for a float slot."""
        slots = list(args)
        if floats is not None:
            slots = [('f', v) for v in floats]
        sp = STACK + STACK_SIZE - 0x10000
        sp &= ~0xf
        frame = struct.pack('<Q', STOP)
        body = b''
        for i, a in enumerate(slots):
            if isinstance(a, tuple):
                word = f2u(a[1])
                if i < 4:
                    self.m.reg_write(XMM[i], word)
            else:
                word = a & 0xffffffffffffffff
                if i < 4:
                    self.m.reg_write(INT_REGS[i], word)
            body += struct.pack('<Q', word)
        body = body.ljust(0x20, b'\0')
        self.m.mem_write(sp - 8, frame + body)
        self.m.reg_write(X.UC_X86_REG_RSP, sp - 8)
        self.m.reg_write(X.UC_X86_REG_MXCSR, 0x1f80)
        try:
            self.m.emu_start(addr, STOP, count=limit)
        except UcError as e:
            rip = self.m.reg_read(X.UC_X86_REG_RIP)
            raise RuntimeError('emulation stopped at %x: %s' % (rip, e)) from None
        rip = self.m.reg_read(X.UC_X86_REG_RIP)
        if rip not in (STOP, STOP + 1):
            raise RuntimeError('instruction budget exhausted at %x' % rip)
        return self.m.reg_read(X.UC_X86_REG_RAX), u2f(self.m.reg_read(X.UC_X86_REG_XMM0))
