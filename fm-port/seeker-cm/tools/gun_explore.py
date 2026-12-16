"""Explore a countermeasure gun's path through the game's per-gun update under emulation.

Research tool for stage 2, slice 2 (specs/stage2-core-design.md section 10). It runs the
pinned executable's own instructions in Unicorn:

  1. the RocketGun constructor 1413ddf20 on a zeroed buffer (the gun image);
  2. the per-gun update 1413e34d0 (vtable slot +130) on that image with a pending request,

and logs what the run touches: every call made from the traced routines (site, target),
every field read in the supplied objects (gun, params, owner and the argument blocks),
every .data global read, and the gun bytes the run changed. Calls are skipped (result 0)
unless their target is listed in EXECUTE, so the log shows what a port has to supply.

Usage: gun_explore.py [--execute ADDR,ADDR...] [--set OBJ+OFF=HEXBYTES ...] [--ptr OBJ+OFF=OBJ ...]
       [--gset ADDR=HEXBYTES ...] [--gptr ADDR=OBJ ...] [--trace ADDR,ADDR...] [--path FILE] [--cover FILE] [--dump DIR] [--register KIND,INDEX [--entry-register]] [--create] [--real N] [--quiet]
Nothing here is a port or a comparison; the instructions remain the authority.
"""
import json
import struct
import sys
from pathlib import Path

import capstone as cs
import unicorn as uc
from unicorn import x86_const as x

from rex import Image

CTOR = 0x1413ddf20
BASE_CTOR = (0x141447540, 0x141447a9a)
UPDATE = 0x1413e34d0
TRACED_STARTS = (0x1413e34d0, 0x1413e6310, 0x1413e7ba0)
OBJECTS = {  # name: (base, size)
    'gun': (0x300000000, 0x1000), 'params': (0x300010000, 0x1000), 'owner': (0x300020000, 0x8000),
    'arg2': (0x300030000, 0x200), 'arg3': (0x300031000, 0x200), 'arg4': (0x300032000, 0x200),
    'arg5': (0x300033000, 0x200), 'registry': (0x300034000, 0x400), 'seed': (0x300035000, 0x10),
    'world': (0x300040000, 0x2000), 'settings': (0x300050000, 0x1000), 'config': (0x300060000, 0x4000),
    'heap': (0x300070000, 0x10000),
    'fm': (0x300300000, 0x10000),
    'aux0': (0x300200000, 0x4000), 'aux1': (0x300210000, 0x4000), 'aux2': (0x300220000, 0x4000),
    'aux3': (0x300230000, 0x4000), 'aux4': (0x300240000, 0x4000), 'aux5': (0x300250000, 0x4000),
    'aux6': (0x300260000, 0x4000), 'aux7': (0x300270000, 0x4000), 'aux8': (0x300280000, 0x4000),
    'aux9': (0x300290000, 0x4000),
    'decoy': (0x3002a0000, 0x4000), 'scene': (0x3002b0000, 0x1000), 'thread': (0x3002c0000, 0x1000),
    'stack': (0x300100000, 0x40000),
}
STOP = 0x3000f0000
ALLOCATE = STOP + 0x118  # slot +18 of the stand-in allocator's vtable at STOP+0x100 range


class Scalar:
    """The game's own sinf, cosf, acosf and asinf in a separate emulator, so a call leaves no trace in the run."""
    ENTRY = {0x146c6fc60, 0x146c70360, 0x146c714f4, 0x146c70c90, 0x146c2f9a0, 0x146c6e9a0, 0x146c6f868, 0x146c70a4c}

    def __init__(self, im):
        self.im = im
        self.m = uc.Uc(uc.UC_ARCH_X86, uc.UC_MODE_64)
        self.m.mem_map(0x10000, 0x10000)
        self.m.mem_write(0x1f000, b'\xc3')
        self.m.hook_add(uc.UC_HOOK_MEM_UNMAPPED, self.page)

    def page(self, m, access, address, size, value, _):
        page = address & ~0xfff
        if not self.im.section(page):
            return False
        m.mem_map(page, 0x1000)
        m.mem_write(page, b''.join((self.im.read(page + o, 0x40) or bytes(0x40)).ljust(0x40, b'\0') for o in range(0, 0x1000, 0x40)))
        return True

    def __call__(self, entry, bits, second=0):
        sp = 0x1e008
        self.m.mem_write(sp, struct.pack('<Q', 0x1f000))
        self.m.reg_write(x.UC_X86_REG_RSP, sp)
        self.m.reg_write(x.UC_X86_REG_MXCSR, 0x1f80)
        self.m.reg_write(x.UC_X86_REG_XMM0, bits)
        self.m.reg_write(x.UC_X86_REG_XMM1, second)
        self.m.emu_start(entry, 0x1f000, count=5000)
        if self.m.reg_read(x.UC_X86_REG_RIP) != 0x1f000:
            raise RuntimeError('scalar function did not return')
        return self.m.reg_read(x.UC_X86_REG_XMM0) & 0xffffffff


class Explore:
    def __init__(self, execute=()):
        self.im = Image()
        self.scalar = Scalar(self.im)
        self.md = cs.Cs(cs.CS_ARCH_X86, cs.CS_MODE_64)
        self.md.detail = True
        self.m = uc.Uc(uc.UC_ARCH_X86, uc.UC_MODE_64)
        self.image_end = self.im.base + max(va + max(vs, rs) for _, va, vs, _, rs, _ in self.im.sections)
        self.pages = set()
        self.execute = set(execute)
        self.traced = []
        for start in TRACED_STARTS:
            lo, hi, _ = self.im.chunk(start)
            self.traced.append((lo, hi))
        self.calls = []
        self.reads = {}
        self.globals = {}
        self.wild = []
        self.tracing = False
        self.heap_used = 0
        self.path = None
        self.last_branch = None
        self.branches = {}
        self.initial = {}
        self.path_seen = set()
        for name, (base, size) in OBJECTS.items():
            self.m.mem_map(base, (size + 0xfff) & ~0xfff)
        self.m.mem_map(STOP & ~0xfff, 0x1000)
        self.m.mem_write(STOP, b'\xc3')
        self.m.hook_add(uc.UC_HOOK_MEM_UNMAPPED, self.unmapped)
        self.m.hook_add(uc.UC_HOOK_MEM_READ, self.read)
        self.m.hook_add(uc.UC_HOOK_CODE, self.code)
        self.cache = {}
        self.retired = []
        self.m.reg_write(x.UC_X86_REG_GS_BASE, OBJECTS['thread'][0])  # gs:[0x58] -> TLS array -> one zero block
        self.m.mem_write(OBJECTS['thread'][0] + 0x58, struct.pack('<Q', OBJECTS['thread'][0] + 0x100))
        self.m.mem_write(OBJECTS['thread'][0] + 0x100, struct.pack('<16Q', *[OBJECTS['thread'][0] + 0x200] * 16))

    # -- memory
    def unmapped(self, m, access, address, size, value, _):
        page = address & ~0xfff
        if self.im.base <= address < self.image_end:
            if page not in self.pages:
                m.mem_map(page, 0x1000)
                self.pages.add(page)
                data = bytearray(0x1000)
                for off in range(0, 0x1000, 0x40):
                    chunk = self.im.read(page + off, 0x40)
                    if chunk:
                        data[off:off + len(chunk)] = chunk
                m.mem_write(page, bytes(data))
                self.initial[page] = bytes(data)
            return True
        self.wild.append((m.reg_read(x.UC_X86_REG_RIP), address, size, access))
        return False

    def image_write(self, address, data):
        """Store into the executable's own data (a .data global), mapping its page first."""
        self.unmapped(self.m, 0, address, len(data), 0, None)
        self.m.mem_write(address, data)

    def where(self, address):
        for name, (base, size) in OBJECTS.items():
            if base <= address < base + size:
                return name, address - base
        return None

    def read(self, m, access, address, size, value, _):
        if not self.tracing:
            return
        rip = m.reg_read(x.UC_X86_REG_RIP)
        hit = self.where(address)
        if hit and hit[0] != 'stack':
            self.reads.setdefault((hit[0], hit[1], size), rip)
        elif self.im.base <= address < self.image_end and self.im.section(address) == '.data' and self.in_traced(rip):
            self.globals.setdefault((address, size), rip)

    def in_traced(self, rip):
        return any(lo <= rip < hi for lo, hi in self.traced)

    # -- calls
    def reg(self, name):
        return self.m.reg_read(getattr(x, 'UC_X86_REG_' + name.upper()))

    def target(self, ins):
        op = ins.operands[0]
        if op.type == cs.x86.X86_OP_IMM:
            return op.imm
        if op.type == cs.x86.X86_OP_REG:
            return self.reg(ins.reg_name(op.reg))
        mem = op.mem
        a = mem.disp
        if mem.base:
            a += ins.address + ins.size if mem.base == cs.x86.X86_REG_RIP else self.reg(ins.reg_name(mem.base))
        if mem.index:
            a += self.reg(ins.reg_name(mem.index)) * mem.scale
        a &= 0xffffffffffffffff
        if self.im.base <= a < self.image_end:
            self.unmapped(self.m, 0, a, 8, 0, None)
            self.unmapped(self.m, 0, a + 7, 1, 0, None)
        try:
            return struct.unpack('<Q', self.m.mem_read(a, 8))[0]
        except uc.UcError:
            return None

    def library(self, target):
        """Services with a real effect: allocator vtable slot +18, memset, memmove."""
        rcx, rdx, r8 = self.reg('rcx'), self.reg('rdx'), self.reg('r8')
        if target == ALLOCATE:
            pointer = OBJECTS['heap'][0] + self.heap_used
            self.heap_used += (rdx + 15) & ~15
            return pointer
        if target == 0x146c78a90:
            self.m.mem_write(rcx, bytes([rdx & 255]) * r8)
            return rcx
        if target == 0x146c783f0:
            self.m.mem_write(rcx, bytes(self.m.mem_read(rdx, r8)))
            return rcx
        return None

    nan_hunt, nan_last, nan_at = None, {}, 0

    def code(self, m, address, size, _):
        if not self.tracing or not self.in_traced(address):
            return
        if self.last_branch is not None:
            site, target_ = self.last_branch
            self.branches.setdefault(site, set()).add('T' if address == target_ else 'N')
            self.last_branch = None
        if self.path is not None and address not in self.path_seen:
            self.path_seen.add(address)
            self.path.append(address)
        if self.nan_hunt is not None and len(self.nan_hunt) < 8:  # where values first stop being numbers
            for r_ in range(16):
                low = m.reg_read(x.UC_X86_REG_XMM0 + r_) & 0xffffffff
                bad = (low & 0x7f800000) == 0x7f800000 and low & 0x7fffff and low != 0xffffffff and low != 0x7fffffff
                if bad and not self.nan_last.get(r_): self.nan_hunt.append((r_, '%x' % self.nan_at))
                self.nan_last[r_] = bad
            self.nan_at = address
        ins = self.cache.get(address)
        if ins is None:
            ins = next(self.md.disasm(bytes(m.mem_read(address, size)), address))
            self.cache[address] = ins
        if ins.mnemonic.startswith('j') and ins.mnemonic != 'jmp' and ins.operands[0].type == cs.x86.X86_OP_IMM:
            self.last_branch = (address, ins.operands[0].imm)
        if ins.mnemonic == 'jmp':
            # a jump that leaves its routine is a tail call: skipped like a call unless its
            # target is run, and then the routine returns to its own caller
            target = self.target(ins)
            here = next(((lo, hi) for lo, hi in self.traced if lo <= address < hi), None)
            if target is None or (here and here[0] <= target < here[1]):
                return
            run = target in self.execute or self.in_traced(target)
            self.calls.append((address, target, run))
            if not run:
                sp = m.reg_read(x.UC_X86_REG_RSP)
                m.reg_write(x.UC_X86_REG_RAX, 0)
                m.reg_write(x.UC_X86_REG_XMM0, 0)
                m.reg_write(x.UC_X86_REG_RIP, struct.unpack('<Q', m.mem_read(sp, 8))[0])
                m.reg_write(x.UC_X86_REG_RSP, sp + 8)
            return
        if ins.mnemonic != 'call':
            return
        target = self.target(ins)
        run = target in self.execute or (target is not None and self.in_traced(target))
        if target == 0x146c07c2c:  # the allocator: a bump allocation in the heap object
            size_ = (m.reg_read(x.UC_X86_REG_RCX) + 15) & ~15
            pointer = OBJECTS['heap'][0] + self.heap_used
            self.heap_used += size_
            self.calls.append((address, target, 'alloc %d' % size_))
            m.reg_write(x.UC_X86_REG_RAX, pointer)
            m.reg_write(x.UC_X86_REG_RIP, address + ins.size)
            return
        if target in Scalar.ENTRY and not run:
            self.calls.append((address, target, 'scalar'))
            m.reg_write(x.UC_X86_REG_XMM0, self.scalar(target, m.reg_read(x.UC_X86_REG_XMM0) & 0xffffffff, m.reg_read(x.UC_X86_REG_XMM1) & 0xffffffff))
            m.reg_write(x.UC_X86_REG_RAX, 0)
            m.reg_write(x.UC_X86_REG_RIP, address + ins.size)
            return
        if target == 0x1431017f0:  # event send: the owner's method 141000790(owner, event), synchronously
            self.calls.append((address, target, 'event'))
            sp = self.reg('rsp') - 8
            m.mem_write(sp, struct.pack('<Q', address + ins.size))
            m.reg_write(x.UC_X86_REG_RSP, sp)
            m.reg_write(x.UC_X86_REG_RDX, self.reg('r8') + 8)
            m.reg_write(x.UC_X86_REG_RCX, OBJECTS['owner'][0])
            m.reg_write(x.UC_X86_REG_RIP, 0x141000790)
            return
        if target == 0x1405ee490:  # registration: the scene takes the object out of the wrapper
            self.calls.append((address, target, 'register'))
            scene, wrapper = OBJECTS['scene'][0], self.reg('rdx')
            n = struct.unpack('<Q', m.mem_read(scene, 8))[0]
            m.mem_write(scene + 8 + 8 * n, bytes(m.mem_read(wrapper, 8)))
            m.mem_write(scene, struct.pack('<Q', n + 1))
            m.mem_write(wrapper + 0x10, b'\x01')
            m.reg_write(x.UC_X86_REG_RAX, 0)
            m.reg_write(x.UC_X86_REG_RIP, address + ins.size)
            return
        if target == 0x140fba740:  # water under the decoy: none, so the game's own sentinel and flag 0
            self.calls.append((address, target, 'water'))
            m.reg_write(x.UC_X86_REG_XMM0, f32(-1e10))
            m.reg_write(x.UC_X86_REG_RAX, 0)
            m.reg_write(x.UC_X86_REG_RIP, address + ins.size)
            return
        if target in (0x1405eeaf0, 0x1405ee9f0):  # the scene drops the decoy: active byte 0
            self.calls.append((address, target, 'retire'))
            scene, rocket = OBJECTS['scene'][0], self.reg('rcx')
            rows = struct.unpack('<32Q', m.mem_read(scene + 8, 256))
            m.mem_write(scene + 0x200 + rows.index(rocket), b'\0')
            m.reg_write(x.UC_X86_REG_RAX, 0)
            m.reg_write(x.UC_X86_REG_XMM0, 0)
            m.reg_write(x.UC_X86_REG_RIP, address + ins.size)
            return
        library = self.library(target)
        if library is not None:
            self.calls.append((address, target, 'library'))
            m.reg_write(x.UC_X86_REG_RAX, library)
            m.reg_write(x.UC_X86_REG_RIP, address + ins.size)
            return
        self.calls.append((address, target, run))
        if not run:
            m.reg_write(x.UC_X86_REG_RAX, 0)
            m.reg_write(x.UC_X86_REG_XMM0, 0)
            m.reg_write(x.UC_X86_REG_RIP, address + ins.size)

    # -- runs
    def start(self, entry, registers, stack_args=(), count=3000000, prepared=None):
        base, size = OBJECTS['stack']
        sp = base + size - 0x2000
        self.m.mem_write(sp, struct.pack('<Q', STOP))
        for i, value in enumerate(stack_args):
            self.m.mem_write(sp + 0x28 + 8 * i, value if isinstance(value, bytes) else struct.pack('<Q', value & 0xffffffffffffffff))
        for name, value in registers.items():
            self.m.reg_write(getattr(x, 'UC_X86_REG_' + name.upper()), value)
        self.m.reg_write(x.UC_X86_REG_RSP, sp)
        self.m.reg_write(x.UC_X86_REG_MXCSR, 0x1f80)
        if prepared is not None:
            prepared()
        try:
            self.m.emu_start(entry, STOP, count=count)
            error = None
        except uc.UcError as exc:
            error = str(exc)
        return error, self.m.reg_read(x.UC_X86_REG_RIP)

    def write(self, name, offset, fmt, *values):
        self.m.mem_write(OBJECTS[name][0] + offset, struct.pack(fmt, *values))

    def image(self, name):
        base, size = OBJECTS[name]
        return bytes(self.m.mem_read(base, size))


def fly(e, args, time, step, snapshot, start_objects):
    """Run the projectile pass for N ticks. The scene object holds: +0 count, +8 decoys,
    +200 active bytes, +240 query indices, +300 the pass's captures and chunk, +400 the
    published-segment rows, +780 a zero resource for the registry the presentation reads."""
    ticks = int(args[args.index('--fly') + 1])
    dump = Path(args[args.index('--fly-dump') + 1]) if '--fly-dump' in args else None
    scene = OBJECTS['scene'][0]
    count = struct.unpack('<Q', e.m.mem_read(scene, 8))[0]
    captures, chunk, arrays = scene + 0x300, scene + 0x340, scene + 0x350
    level = struct.unpack('<Q', e.m.mem_read(OBJECTS['world'][0] + 0x3d8, 8))[0]
    e.m.mem_write(scene + 0x200, b'\1' * count)
    e.m.mem_write(captures, struct.pack('<5Q', scene + 0x380, scene + 0x390, scene + 0x394, scene + 0x398, 0))
    e.m.mem_write(chunk, struct.pack('<HHIQ', 0, 0, count, arrays))
    e.m.mem_write(arrays, struct.pack('<3Q', scene + 8, scene + 0x200, scene + 0x240))
    e.m.mem_write(scene + 0x378, struct.pack('<2Q', captures, level))
    e.m.mem_write(scene + 0x394, struct.pack('<f', step))
    e.image_write(0x147b99888, struct.pack('<QQI', 0, scene + 0x400, 8))
    blank = scene + 0x780                                   # registry 147ba3620: an all-zero resource
    e.m.mem_write(blank, struct.pack('<2Q', blank + 0x10, blank + 0x10))
    e.image_write(0x147ba3620, struct.pack('<Q', blank))
    e.calls.clear(); e.reads.clear(); e.globals.clear(); e.wild.clear()
    sp = OBJECTS['stack'][0] + OBJECTS['stack'][1] - 0x2000
    general = [getattr(x, 'UC_X86_REG_' + r) for r in 'RAX RBX RDX RSI RDI RBP R8 R9 R10 R11 R12 R13 R14 R15'.split()]
    first = []
    for k in range(1, ticks + 1):
        for r in general: e.m.reg_write(r, 0)
        for r in range(16): e.m.reg_write(x.UC_X86_REG_XMM0 + r, 0)
        when = time + k * step
        if k == 1:
            e.m.mem_write(sp, struct.pack('<Q', STOP))
            snapshot()
        e.write('world', 0x2e0, '<d', when)
        e.m.mem_write(scene + 0x390, struct.pack('<f', when))
        e.image_write(0x147b99888, struct.pack('<Q', 0))
        before = len(e.calls)
        error, rip = e.start(0x140308040, {'rcx': scene + 0x378, 'rdx': chunk})
        rocket = struct.unpack('<Q', e.m.mem_read(scene + 8, 8))[0]
        body = struct.unpack('<31f', bytes(e.m.mem_read(rocket + 0x244, 124)))
        active = bytes(e.m.mem_read(scene + 0x200, count))
        done = not any(active)
        if k <= 2 or k % 24 == 0 or error or done:
            print('tick %d: %s pos %.2f %.2f %.2f vel %.2f %.2f %.2f time %.4f active %s | services %s' % (
                k, error or 'ok', *body[:3], *body[7:10], body[13], active.hex(),
                ' '.join(sorted({'%x' % t_ for s_, t_, r_ in e.calls[before:] if r_ is not True and t_}))))
        if error:
            print('  stopped at %x' % rip, ['%x->%x' % (w[0], w[1]) for w in e.wild[:3]]); break
        if k == 1 and '--reads' in args:
            for (ad, sz), rp in sorted(e.globals.items()):
                print('  global %x size %d = %s by %x' % (ad, sz, bytes(e.m.mem_read(ad, min(sz, 8)))[::-1].hex(), rp))
            for (nm, of, sz), rp in sorted(e.reads.items()):
                if nm not in ('heap', 'decoy', 'scene'):
                    print('  %s+%x size %d = %s by %x' % (nm, of, sz, bytes(e.m.mem_read(OBJECTS[nm][0] + of, min(sz, 8)))[::-1].hex(), rp))
        if done: break
    if dump:
        dump.mkdir(parents=True, exist_ok=True)
        pages = sorted(p_ for p_ in e.initial if e.im.section(p_) != '.text')
        def pack(regions):
            return struct.pack('<I', len(regions)) + b''.join(struct.pack('<QQI', b_, len(d_), w_) + d_ for b_, d_, w_ in regions)
        head = struct.pack('<6Q', 0x140308040, scene + 0x378, chunk, 0, 0, sp)
        (dump / 'start.bin').write_bytes(head + pack([(OBJECTS[n][0], start_objects[n], 1) for n in OBJECTS] + [(p_, e.initial[p_], 1) for p_ in pages]))
        (dump / 'final_original.bin').write_bytes(pack([(OBJECTS[n][0], e.image(n), 1) for n in OBJECTS] + [(p_, bytes(e.m.mem_read(p_, 0x1000)), 1) for p_ in pages]))
        (dump / 'calls_original.txt').write_text(''.join('%x %x\n' % (s, t_ or 0) for s, t_, run in e.calls if run is False or isinstance(run, str)))
        (dump / 'fly.txt').write_text('%d %r %r\n' % (k, time, step))


def f32(v):
    return struct.unpack('<I', struct.pack('<f', v))[0]


def main():
    args = sys.argv[1:]
    execute = set()
    sets = []
    quiet = '--quiet' in args
    for i, a in enumerate(args):
        if a == '--execute':
            execute |= {int(v, 16) for v in args[i + 1].split(',')}
        if a == '--set':
            sets.append(args[i + 1])
        if a == '--ptr':
            target, name = args[i + 1].split('=')
            base_name, off = target.split('+')
            sets.append('%s+%s=%s' % (base_name, off, struct.pack('<Q', OBJECTS[name][0]).hex()))
    e = Explore(execute)
    for i, a_ in enumerate(args):
        if a_ == '--trace':  # run these functions too and log the calls they make
            for v in args[i + 1].split(','):
                lo, hi, _ = e.im.chunk(int(v, 16))
                e.traced.append((lo, hi))
    gun, params, owner = (OBJECTS[k][0] for k in ('gun', 'params', 'owner'))
    # 1. the game's own constructor: gun, params, owner (1413ddf20; base 141447540 is a leaf)
    e.traced.append(BASE_CTOR)
    lo, hi, _ = e.im.chunk(CTOR)
    e.traced.append((lo, hi))
    e.tracing = True
    error, rip = e.start(CTOR, {'rcx': gun, 'rdx': params, 'r8': owner})
    print('constructor: error %s, stopped at %x, calls %s' % (error, rip, [(hex(s), hex(t or 0), r) for s, t, r in e.calls]))
    constructed = e.image('gun')
    e.calls.clear(); e.reads.clear(); e.globals.clear()
    del e.traced[-2:]
    # 2. the loader's stores for a countermeasure gun and one status refresh on the intact
    #    aircraft (recovery-gun-state.md), then a pending request for group 0
    time, step = 10.0, 0.02083333395421505
    e.write('gun', 0x2c0, '<h', 20)
    e.write('gun', 0x5b9, '<B', 1)
    e.write('gun', 0x324, '<B', 1); e.write('gun', 0x329, '<B', 1); e.write('gun', 0x32a, '<B', 1)
    e.write('gun', 0x528, '<B', 1); e.write('gun', 0x52a, '<B', 1); e.write('gun', 0x648, '<f', time)
    e.write('gun', 0x630, '<I', 1)
    e.write('params', 0x9c, '<i', 20); e.write('params', 0xa0, '<i', 1); e.write('params', 0xa8, '<I', 1)
    e.write('params', 0xb0 + 0x80, '<ii', 10, 10)
    e.write('owner', 0x90, '<II', 0x40100, 0x8001)
    e.write('seed', 0, '<I', 0x12345678)
    # world object [147bbe898] with a running clock, settings object [147bbde80]
    e.image_write(0x147bbe898, struct.pack('<Q', OBJECTS['world'][0]))
    e.image_write(0x147bbde80, struct.pack('<Q', OBJECTS['settings'][0]))
    e.image_write(0x147bc0780, struct.pack('<Q', OBJECTS['config'][0]))
    e.write('world', 0x1d4, '<f', 1.0)
    e.write('world', 0x2e0, '<d', time)
    for i, a_ in enumerate(args):
        if a_ == '--gset':
            address, data = args[i + 1].split('=')
            e.image_write(int(address, 16), bytes.fromhex(data))
        if a_ == '--gptr':
            address, name = args[i + 1].split('=')
            e.image_write(int(address, 16), struct.pack('<Q', OBJECTS[name][0]))
    for s in sets:
        target, data = s.split('=')
        name, off = target.split('+')
        e.m.mem_write(OBJECTS[name][0] + int(off, 16), bytes.fromhex(data))
    dump = None
    for i, a_ in enumerate(args):
        if a_ == '--dump':  # write start and final memory for tools/gun_lowered_check
            dump = Path(args[i + 1])
            dump.mkdir(parents=True, exist_ok=True)
    start_objects = {}

    def snapshot():
        for page in list(e.initial):  # presets were stored after the page was first mapped
            e.initial[page] = bytes(e.m.mem_read(page, 0x1000))
        start_objects.update({name: e.image(name) for name in OBJECTS})
    for i, a_ in enumerate(args):
        if a_ == '--real':  # the real loaded property, geometry and mass records of one decoy (0..23)
            packets = Path(__file__).resolve().parents[3] / 'outputs/seeker-cm-recovery/decoy-packets'
            n = int(args[i + 1])
            row = json.loads((packets / 'cm-rocket-properties.json').read_text())['profiles'][n]
            record = (packets / 'cm-rocket-properties.bin').read_bytes()[row['offset']:row['offset'] + 2688]
            inputs = json.loads((packets / 'ir-cm-inputs.json').read_text())
            same = next(p_ for p_ in inputs['profiles'] if p_['asset'] == row['asset'] and p_['path'] == row['path'])
            blob = (packets / 'ir-cm-inputs.bin').read_bytes()
            part = {r['kind']: blob[r['offset']:r['offset'] + r['bytes']] for r in same['variants'][0]['regions'] if r['kind'] != 'vector'}
            at = OBJECTS['decoy'][0]
            e.m.mem_write(at, record)                                   # the registries share one id
            e.m.mem_write(at + 0x1000, part['geometry128'])
            e.m.mem_write(at + 0x1100, part['mass_resource72'])
            for k, (registry, id_, target) in enumerate(((0x147bac950, 1, at), (0x147ba33c0, 1, at + 0x1000), (0x147ba34f0, 1, at + 0x1100))):
                chunk = at + 0x2000 + 0x400 * k
                e.m.mem_write(chunk + 8 * id_, struct.pack('<Q', target))
                e.image_write(registry, struct.pack('<Q', chunk))
                e.image_write(registry + 0x60, struct.pack('<I', id_ + 1))
            e.m.mem_write(OBJECTS['aux1'][0], struct.pack('<ii', 1, -1))  # the ammunition entry
            e.m.mem_write(OBJECTS['world'][0] + 0x400, struct.pack('<Q', OBJECTS['aux5'][0]))  # player controller
            e.m.mem_write(OBJECTS['world'][0] + 0x3d8, struct.pack('<Q', at + 0x3000))  # level object: +478 water datum 0
            print('decoy %d: %s %s' % (n, row['asset'].split('/')[-1], '/'.join(map(str, row['path']))))
    if '--ctor-frames' in args:
        print('constructed frames:', [['%.3g' % v for v in struct.unpack('<12f', bytes(e.m.mem_read(gun + f_, 48)))] for f_ in (0x98, 0xc8, 0xf8, 0x128, 0x158, 0x188, 0x1b8)])
    if '--create' in args:  # what the factory 141439a30 needs: allocator and class table
        table = OBJECTS['registry'][0] + 0x280
        e.m.mem_write(table, struct.pack('<IIQ', 0x2c8f7a75, 0, 5))  # class key; its index at +8
        e.image_write(0x14803758c, struct.pack('<I', 0))
        # the owner's entity 0x401 (slot 1) exists, so the launch event is sent
        entities = OBJECTS['scene'][0] + 0x800
        e.m.mem_write(entities, struct.pack('<HHIHHI', 0xffff, 0, 0, 0, 0, 1 << 8))
        e.write('owner', 0x88, '<I', (1 << 10) | 1)
        e.image_write(0x148037638, struct.pack('<Q', entities))
        e.image_write(0x148037640, struct.pack('<I', 2))
        e.image_write(0x148037658, struct.pack('<I', 2))
        e.image_write(0x148037c04, struct.pack('<IQQ', 0, entities + 0x110, entities + 0x100))  # deferred message ring
        e.write('config', 0x2814, '<f', 1.0)      # gameparams rocketArcadeTimeLifeMult
        e.write('config', 0x2d20, '<f', -1.0)     # gameparams rocketDetonationDepth (default, off)
        e.write('config', 0x1d84, '<I', 48)       # gameparams missileMaxTicksPerFrame (the loader's default)
        e.write('settings', 0x35, '<B', 1)        # realistic gunnery (inferred, recovery-gun-state.md)
        e.image_write(0x148037590, struct.pack('<Q', table))
        e.image_write(0x148037598, struct.pack('<Q', table + 8))
        e.m.mem_write(table + 0x20, struct.pack('<Q', table + 0x30))
        e.m.mem_write(table + 0x30, b''.join(struct.pack('<Q', STOP + 0x100 + 8 * k) for k in range(12)))
        e.image_write(0x148036110, struct.pack('<Q', table + 0x20))
    if '--pose' in args:  # aircraft at the old and the new tick: {double position[3], float quaternion[4]}, velocities
        q = (0.0, 0.0, 0.17364818, 0.98480775)
        height = float(args[args.index('--height') + 1]) if '--height' in args else 3000.0
        v = (250.0, 12.0, -3.0)
        for k, name in enumerate(('arg2', 'arg3')):
            e.write(name, 0, '<3d4f', 1000.0 + k * step * v[0], height + k * step * v[1], 500.0 + k * step * v[2], *q)
        for name in ('arg4', 'arg5'):
            e.write(name, 0, '<3f', *v)
        for field in (0x98, 0xc8, 0xf8, 0x128, 0x158, 0x188, 0x1b8):  # identity mount frames
            e.write('gun', field, '<12f', 1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0)
    register = None
    for i, a_ in enumerate(args):
        if a_ == '--register':  # KIND,INDEX: register the gun with the controller (aux8) first
            register = [int(v) for v in args[i + 1].split(',')]
    entry, entry_regs, entry_stack = UPDATE, None, None
    if register:
        controller, lists = OBJECTS['aux8'][0] + 0x2d0, OBJECTS['aux9'][0]
        e.m.mem_write(controller, bytes(0x500))
        for field, where_, capacity in ((0x38, 0, 16), (0x50, 0x100, 16), (0x80 + 0x18 * register[0], 0x200, 16), (0x2c0 + 0x18 * 14, 0x300, 16)):
            e.m.mem_write(controller + field, struct.pack('<QQII', lists + where_, 0, 0, capacity))
        e.m.mem_write(controller + 0x68, struct.pack('<QQ', lists + 0x400, lists + 0x400 + 0x18 * 24))
        e.m.mem_write(lists, bytes(0x800))
        ids = OBJECTS['registry'][0] + 0x200
        e.m.mem_write(ids, struct.pack('<3i', -1, -1, -1))
        entry_regs = {'rcx': controller, 'rdx': 14, 'r8': register[0], 'r9': register[1]}
        entry_stack = [ids, 3, gun]
        if '--entry-register' in args:  # the registration itself is the compared run
            entry = 0x1414cffc0
        else:
            error, rip = e.start(0x1414cffc0, entry_regs, entry_stack)
            print('registration: error %s, gun ids %s' % (error, struct.unpack('<4i', bytes(e.m.mem_read(gun + 0x10, 16)))))
            e.calls.clear(); e.reads.clear(); e.globals.clear()
    before = e.image('gun')
    path_file = None
    for i, a_ in enumerate(args):
        if a_ == '--path':  # write the executed instructions of the traced routines, in address order
            path_file = args[i + 1]
            e.path = []
    stack = entry_stack if entry != UPDATE else [OBJECTS['arg5'][0], OBJECTS['registry'][0], struct.pack('<fI', step, 0), 0,
             struct.pack('<fI', time, 0), OBJECTS['seed'][0], 1, struct.pack('<fI', 1.0, 0)]
    regs = entry_regs if entry != UPDATE else {'rcx': gun, 'rdx': OBJECTS['arg2'][0], 'r8': OBJECTS['arg3'][0], 'r9': OBJECTS['arg4'][0]}
    error, rip = e.start(entry, regs, stack, prepared=snapshot)
    print('update: error %s, stopped at %x (%s)' % (error, rip, 'returned' if rip == STOP else 'inside'))
    for rip_, address, size, access in e.wild[:6]:
        print('  wild access at %x: address %x size %d' % (rip_, address, size))
    print('calls (%d):' % len(e.calls))
    for site, target, run in e.calls:
        note = ''
        if target is not None:
            c = e.im.chunk(target)
            note = 'fn %x' % c[0] if c else ('leaf' if e.im.base <= target < e.image_end else 'outside')
        print('  %x -> %s %s%s' % (site, hex(target) if target is not None else '?', note, (' ' + run if isinstance(run, str) else ' RUN' if run else '')))
    if not quiet:
        by = {}
        for (name, off, size), rip_ in sorted(e.reads.items()):
            by.setdefault(name, []).append('+%x/%d' % (off, size))
        for name, items in by.items():
            print('reads %s (%d): %s' % (name, len(items), ' '.join(items)))
        if '--readers' in args:
            for (name, off, size), rip_ in sorted(e.reads.items()):
                if name in ('arg2', 'arg3', 'arg4', 'arg5', 'gun', 'params', 'aux0', 'aux1', 'config', 'settings', 'fm', 'owner', 'world'): print('reader %s+%x/%d at %x fn %x' % (name, off, size, rip_, (e.im.chunk(rip_) or (0,))[0]))
        print('globals read (%d): %s' % (len(e.globals), ' '.join('%x/%d' % k for k in sorted(e.globals))))
    for i, a_ in enumerate(args):
        if a_ == '--cover':  # merge executed instructions and branch outcomes into a JSON file
            import os
            name = args[i + 1]
            data = json.load(open(name)) if os.path.exists(name) else {'instructions': [], 'branches': {}, 'runs': []}
            seen = set(data['instructions']) | {hex(v) for v in (e.path or [])}
            data['instructions'] = sorted(seen)
            for site, outcomes in e.branches.items():
                data['branches'][hex(site)] = ''.join(sorted(set(data['branches'].get(hex(site), '')) | outcomes))
            data['runs'].append(' '.join(args))
            json.dump(data, open(name, 'w'), indent=0)
            one = [k for k, v in data['branches'].items() if len(v) == 1]
            print('coverage: %d instructions, %d conditional jumps, %d seen one way only' % (len(data['instructions']), len(data['branches']), len(one)))
    if '--fly' in args:  # N ticks of the game's projectile pass 140308040 over the created decoys
        fly(e, args, time, step, snapshot, start_objects)
    if path_file:
        lines = []
        counts = {}
        for address in sorted(e.path):
            c = e.im.chunk(address)
            start = c[0] if c else 0
            for lo, hi in e.traced:
                if lo <= address < hi:
                    start = lo
            counts[start] = counts.get(start, 0) + 1
            ins = next(e.md.disasm(bytes(e.m.mem_read(address, 16)), address))
            lines.append('%x %x: %s %s' % (start, address, ins.mnemonic, ins.op_str))
        open(path_file, 'w', encoding='utf-8', newline='\n').write('\n'.join(lines) + '\n')
        print('executed instructions per routine: ' + ' '.join('%x:%d' % kv for kv in sorted(counts.items())))
    if dump:
        def pack(regions):
            out = bytearray(struct.pack('<I', len(regions)))
            for base, data, writable in regions:
                out += struct.pack('<QQI', base, len(data), writable) + data
            return bytes(out)
        data_pages = sorted(p_ for p_ in e.initial if e.im.section(p_) != '.text')
        sp = OBJECTS['stack'][0] + OBJECTS['stack'][1] - 0x2000
        regions = [(OBJECTS[n][0], start_objects[n], 1) for n in OBJECTS] + [(p_, e.initial[p_], 1) for p_ in data_pages]
        (dump / 'start.bin').write_bytes(struct.pack('<6Q', entry, regs['rcx'], regs['rdx'], regs['r8'], regs['r9'], sp) + pack(regions))
        final = [(OBJECTS[n][0], e.image(n), 1) for n in OBJECTS] + [(p_, bytes(e.m.mem_read(p_, 0x1000)), 1) for p_ in data_pages]
        (dump / 'final_original.bin').write_bytes(pack(final))
        (dump / 'calls_original.txt').write_text(''.join('%x %x\n' % (s, t_ or 0) for s, t_, run in e.calls if run is False or isinstance(run, str)))
        print('dump: %d regions, %d image pages, error %s' % (len(regions), len(data_pages), error))
    if '--decoy' in args:  # the body of the decoy the run created
        heap = e.image('heap')
        at = heap.find(struct.pack('<Q', 0x146d9b1c0))
        if at >= 0:
            for name, off in (('current +244', 0x244), ('previous +1c8', 0x1c8)):
                print('decoy %s:' % name, ' '.join('%.6g' % v_ for v_ in struct.unpack_from('<14f', heap, at + off)))
            print('decoy birth +384 %.6g lifetime +75c %.6g caliber +150 %.6g seed +45c %x' % (*struct.unpack_from('<f', heap, at + 0x384), *struct.unpack_from('<f', heap, at + 0x75c), *struct.unpack_from('<f', heap, at + 0x150), *struct.unpack_from('<I', heap, at + 0x45c)))
    after = e.image('gun')
    changed = [i for i in range(len(after)) if after[i] != before[i]]
    runs = []
    for i in changed:
        if runs and i == runs[-1][1] + 1:
            runs[-1][1] = i
        else:
            runs.append([i, i])
    print('gun bytes changed by the update: ' + ' '.join('+%x..%x=%s' % (a, b, after[a:b + 1].hex()) for a, b in runs))
    nz = [i for i in range(0, 0xa90, 4) if constructed[i:i + 4] != b'\0\0\0\0']
    print('constructor image: %d non-zero dwords' % len(nz))


if __name__ == '__main__':
    main()
