"""Whole-tick check: the core against the game's instructions, from the same jet image.

Usage: cm_engine_check.py REFERENCE_REPO ACES_EXE [--no-build] [UNIT:KEYS ...]
core/cm_engine_test (built here with WSL g++) flies a script of key presses. The same image,
poses and selector requests then go through the original instructions in Unicorn, in the
same order with the same answers at the boundary. Objects, decoys, stack and image pages must
be equal byte for byte at the end. Outputs: outputs/seeker-cm-recovery/engine-check (ignored).
"""
import json
import struct
import subprocess
import sys
from pathlib import Path

import unicorn.x86_const as x

import cm_unit_image as u
import gun_explore as g

HERE = Path(__file__).resolve().parent
OUT = u.ROOT / 'outputs' / 'seeker-cm-recovery' / 'engine-check'
DEFAULT = [  # one jet per kind of launcher set; the first flies until every decoy is gone
    'av_8b_plus:..R..T..B=760', 'saab_jas39c:..R.R.T.B.RRR.TT.R=30', 'f_15c_baz_msip:..R.R.R.T.T.T.B.B=30',
    'j_10a_killstreak:..R.T.B.R.R=30', 'f_16d_block_40_barak_2:..B.B.R.T=20', 'j_11a:..R.R.T.B=30',
    'tornado_f3_late:..R.R.R.R.R.R.R.R.R.R.R.T=5', 'rafale_c_f3:..R.T.B.R.T.B=20']
AT = {k: v[0] for k, v in u.LAYOUT.items()}


def wsl(path):
    p = str(path).replace('\\', '/')
    return '/mnt/' + p[0].lower() + p[2:]


def call(b, entry, stack, **registers):
    for r in 'RAX RBX RCX RDX RSI RDI RBP R8 R9 R10 R11 R12 R13 R14 R15'.split():
        b.m.reg_write(getattr(x, 'UC_X86_REG_' + r), 0)
    for r in range(16):
        b.m.reg_write(x.UC_X86_REG_XMM0 + r, 0)
    error, rip = b.start(entry, registers, stack)
    if error:
        raise RuntimeError('%x: %s at %x %s' % (entry, error, rip, [tuple(map(hex, w[:2])) for w in b.wild[:2]]))


def hash_word(v):
    v &= 0xffffffff
    m = v ^ (v >> 16)
    p = m * 0x21f0aaad
    return (p ^ (p >> 32)) & 0xffffffff


def original(b, info, loads, poses, requests):
    """The tick of core/cm_engine.h, with the game's instructions."""
    m, step = b.m, u.STEP
    q = lambda f, *v: struct.pack(f, *v)
    for j, load in enumerate(loads):
        p = AT['params'] + 0x1000 * j
        m.mem_write(p + 0x130, q('<ii', load[1], load[1]))
        if struct.unpack('<I', m.mem_read(p + 0xa8, 4))[0] > 1: m.mem_write(p + 0x1d0, q('<ii', load[2], load[2]))
    b.image_write(0x147b202b8, q('<I', 1234567))
    b.free = []
    previous, high = poses[0], 0
    for k, pose in enumerate(poses, 1):
        t = k * step
        now = struct.unpack('<f', q('<f', t))[0]
        m.mem_write(AT['world'] + 0x2e0, q('<d', t)); b.image_write(0x148037c04, q('<I', 0))
        a = AT['args']
        m.mem_write(a, previous[:40]); m.mem_write(a + 0x40, pose[:40])
        m.mem_write(a + 0x80, q('<3f', *struct.unpack_from('<3d', previous, 40))); m.mem_write(a + 0xa0, q('<3f', *struct.unpack_from('<3d', pose, 40)))
        m.mem_write(AT['fm'] + 0x15b0, pose[40:64]); m.mem_write(AT['fm'] + 0x15e0, pose[64:88]); m.mem_write(AT['fm'] + 0x8870, pose[64:88])
        for gun, groups, i0, i1, wanted in requests.get(k, ()):
            stack = [q('<fI', step, 0), q('<fI', now, 0), 0]
            if groups:
                m.mem_write(a + 0x800, q('<I', groups) + bytes([i0, i1][:groups]))
                call(b, 0x1413e13d0, stack, rcx=AT['gun'] + 0x1000 * gun, rdx=a + 0x800, r9=AT['weapons'] + 0x2d0)
            else:
                call(b, 0x1413e18f0, stack, rcx=AT['gun'] + 0x1000 * gun, rdx=wanted, r9=AT['weapons'] + 0x2d0)
        bucket = int(float(now) / float(struct.unpack('<f', q('<f', step))[0])) + 1
        for j, load in enumerate(loads):
            base = 2 * bucket + load[0] * 0x3c6ef372
            m.mem_write(a + 0xc0, q('<I', hash_word(base + 0x9f6c7f32) >> 1))
            stack = [a + 0xa0, AT['weapons'] + 0x2d0, q('<fI', step, 0), 0, q('<fI', now, 0), a + 0xc0, 1, q('<fI', 1.0, 0)]
            call(b, 0x1413e34d0, stack, rcx=AT['gun'] + 0x1000 * j, rdx=a, r8=a + 0x40, r9=a + 0x80)
        s = AT['scene']
        live = bytes(m.mem_read(s + u.SCENE_ACTIVE, u.SCENE_CAP))
        high = max(high, live.rstrip(b'\0').__len__())
        if high:
            m.mem_write(s + u.SCENE_CHUNK + 4, q('<I', high)); m.mem_write(s + u.SCENE_TIME, q('<f', now)); b.image_write(0x147b99888, q('<Q', 0))
            call(b, 0x140308040, (), rcx=s + 0x30, rdx=s + u.SCENE_CHUNK)
            high = len(bytes(m.mem_read(s + u.SCENE_ACTIVE, u.SCENE_CAP)).rstrip(b'\0'))
        previous = pose
    # after the flight the test program asks every dispenser for its mass, position and drag
    mass = drag = 0.0
    xmm0 = lambda: struct.unpack('<f', q('<I', m.reg_read(x.UC_X86_REG_XMM0) & 0xffffffff))[0]
    for j in range(len(loads)):
        call(b, 0x1413ef750, (), rcx=AT['gun'] + 0x1000 * j, rdx=AT['stack'] + 0x100)
        mass += xmm0()
        call(b, 0x1413ef900, (), rcx=AT['gun'] + 0x1000 * j)
        drag += xmm0()
    return 'dispensers add %.3f kg, drag %.6f' % (mass, drag)


def main():
    ref, binary = sys.argv[1], sys.argv[2]
    OUT.mkdir(parents=True, exist_ok=True)
    cases = [a for a in sys.argv[3:] if a != '--no-build']
    skip = len(cases) != len(sys.argv[3:])
    if not skip: subprocess.run([sys.executable, '-B', str(HERE / 'gun_lift.py'), ref, binary], check=True, capture_output=True)
    build = subprocess.run(['wsl.exe', '--exec', 'true'] if skip else ['wsl.exe', '--exec', 'g++', '-std=c++17', '-O2', '-ffp-contract=off', '-fno-fast-math', '-fno-math-errno', '-include', 'cmath',
                            '-o', wsl(OUT / 'cm_engine_test'), wsl(u.ROOT / 'fm-port/seeker-cm/core/cm_engine_test.cpp')], capture_output=True, text=True)
    if build.returncode:
        print(build.stderr[:3000]); return 2
    src, bad = u.load_sources(), 0
    for case in cases or DEFAULT:
        unit, keys = case.split(':')
        d = OUT / unit; d.mkdir(exist_ok=True)
        b = u.Builder()
        info = u.build(b, src, unit)
        u.write(b, d / 'start.cmi', info)
        half = info['guns'][0]['capacity'] // 2              # the slider's default, per launcher file
        loads = []
        for gun in info['guns']:
            top = next(o['capacity'] for o in info['guns'] if o['launcher'] == gun['launcher'])
            first = min(gun['capacity'], top // 2) if len(gun['groups']) > 1 else gun['capacity']
            second = min(top - top // 2, gun['capacity'] - first) if len(gun['groups']) > 1 else 0
            weight = [2 if set(k) == {'flr', 'chff'} else int(k[0] == 'chff') for k in gun['groups']] + [0]
            loads.append((gun['flat'], first, second, weight[0], weight[1]))
        run = subprocess.run(['wsl.exe', '--exec', wsl(OUT / 'cm_engine_test'), wsl(d / 'start.cmi'), keys, ','.join(':'.join(map(str, l)) for l in loads), wsl(d)], capture_output=True, text=True)
        print(unit, keys, loads); print('\n'.join('  ' + line for line in run.stdout.splitlines()[-30:]), run.stderr[-300:])
        if run.returncode:
            bad += 1; continue
        raw = (d / 'poses.bin').read_bytes()
        if (OUT / 'cm-core.wasm').exists():
            web = subprocess.run(['node', str(HERE / 'cm_core_node.mjs'), str(OUT / 'cm-core.wasm'), str(d / 'start.cmi'), str(d / 'poses.bin'), keys], capture_output=True, text=True)
            pick = lambda text: [line.split('digest ')[1][:16] for line in text.splitlines() if line.startswith('tick ')]
            same = pick(web.stdout) == pick(run.stdout) and bool(pick(run.stdout))
            bad += not same
            print('  browser build %s: %s' % ('gives the same digests' if same else 'DIFFERS', (web.stdout.strip().splitlines() or [web.stderr[-200:]])[-1]))
        requests = {}
        for line in (d / 'requests.txt').read_text().splitlines():
            v = list(map(int, line.split())); requests.setdefault(v[0], []).append(v[1:])
        weights = original(b, info, loads, [raw[i:i + 88] for i in range(0, len(raw), 88)], requests)
        memory = (d / 'memory.bin').read_bytes()
        differences = int(weights not in run.stdout)
        if differences: print('  mass or drag differs, original: ' + weights)
        for name, (base, size) in u.LAYOUT.items():
            mine, theirs = memory[base - 0x300000000:base - 0x300000000 + size], bytes(b.m.mem_read(base, size))
            diff = [i for i in range(size) if mine[i] != theirs[i]]
            if diff:
                differences += 1
                print('  %s: %d bytes differ, first +%x core %s original %s' % (name, len(diff), diff[0], mine[diff[0] & ~3:][:8].hex(), theirs[diff[0] & ~3:][:8].hex()))
        at = 0x200000
        while at < len(memory):
            base = struct.unpack_from('<Q', memory, at)[0]; mine = memory[at + 8:at + 0x1008]; at += 0x1008
            theirs = bytes(b.m.mem_read(base, 0x1000))
            diff = [i for i in range(0x1000) if mine[i] != theirs[i]]
            if diff: differences += 1; print('  page %x: %d bytes differ, first +%x' % (base, len(diff), diff[0]))
        print('  %s' % ('EQUAL' if not differences else 'DIFFERENT: %d regions' % differences))
        bad += bool(differences)
        (d / 'memory.bin').unlink()
    print('%d different or failed' % bad)
    return 1 if bad else 0


if __name__ == '__main__':
    raise SystemExit(main())
