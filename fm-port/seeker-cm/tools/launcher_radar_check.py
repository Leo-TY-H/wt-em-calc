"""Compare the launcher radar reading with the game's own routines (research).

Each check feeds the same random inputs to a routine of the pinned executable,
run under emulation (`radar_emu.py`), and to the reference model
(`launcher_radar_model.py`), and reports the largest difference.

Usage: launcher_radar_check.py [name ...] [--n N] [--seed S] [--json PATH]
"""
import json
import math
import struct
import sys
from pathlib import Path

import numpy as np

import launcher_radar_model as M
from radar_emu import Emu

REC = 0x8c


def put_record(e, a, r):
    e.write(a, bytes(REC))
    e.wf(a + 0, r.head)
    e.wf(a + 4, r.az, r.el, r.w0, r.w1, r.rng, r.spd)
    e.wu(a + 0x28, r.ident)
    e.wf(a + 0x2c, r.time)
    e.wb(a + 0x30, r.cls)
    e.wf(a + 0x38, *r.pos, *r.quat, *r.vel)
    e.wf(a + 0x60, r.start, r.coasted)
    e.wb(a + 0x68, r.rejected)
    e.wf(a + 0x6c, *r.err)
    e.wf(a + 0x78, r.az_rate, r.el_rate, r.rng_rate, r.spd_rate)


def get_record(e, a):
    r = M.Record()
    r.head = e.rf(a)
    r.az, r.el, r.w0, r.w1, r.rng, r.spd = e.rf(a + 4, 6)
    r.ident = struct.unpack('<i', e.read(a + 0x28, 4))[0]
    r.time = e.rf(a + 0x2c)
    r.cls = e.rb(a + 0x30)
    v = e.rf(a + 0x38, 10)
    r.pos, r.quat, r.vel = np.array(v[0:3]), tuple(v[3:7]), np.array(v[7:10])
    r.start, r.coasted = e.rf(a + 0x60, 2)
    r.rejected = e.rb(a + 0x68)
    r.err = np.array(e.rf(a + 0x6c, 3))
    r.az_rate, r.el_rate, r.rng_rate, r.spd_rate = e.rf(a + 0x78, 4)
    return r


def rand_quat(rng):
    q = rng.normal(size=4)
    q /= np.linalg.norm(q)
    return tuple(float(x) for x in q)


def rand_pose(rng):
    return rng.uniform(-20000, 20000, 3) * np.array([1, 0.3, 1]) + np.array([0, 6000, 0]), rand_quat(rng), rng.uniform(-400, 400, 3)


def rand_record(rng):
    r = M.Record()
    r.az, r.el = float(rng.uniform(-1.2, 1.2)), float(rng.uniform(-1.0, 1.0))
    r.rng, r.spd = float(rng.uniform(300, 80000)), float(rng.uniform(-900, 900))
    r.pos, r.quat, r.vel = rand_pose(rng)
    r.time = float(rng.uniform(10, 500))
    r.start = r.time - float(rng.uniform(0, 30))
    r.coasted = float(rng.uniform(0, 2))
    r.az_rate, r.el_rate = (float(x) for x in rng.uniform(-0.2, 0.2, 2))
    r.rng_rate, r.spd_rate = float(rng.uniform(-600, 600)), float(rng.uniform(-80, 80))
    r.ident = int(rng.integers(1, 1000))
    return r


class Diff:
    def __init__(self):
        self.worst = {}

    def add(self, key, native, model, scale=1.0):
        d = float(np.max(np.abs(np.asarray(native, float) - np.asarray(model, float)))) / scale
        if d > self.worst.get(key, 0.0) or key not in self.worst:
            self.worst[key] = max(d, self.worst.get(key, 0.0))

    def angle(self, key, native, model):
        d = abs((native - model + math.pi) % (2 * math.pi) - math.pi)
        self.worst[key] = max(d, self.worst.get(key, 0.0))


def record_diff(d, native, model, prefix=''):
    d.angle(prefix + 'az', native.az, model.az)
    d.angle(prefix + 'el', native.el, model.el)
    d.add(prefix + 'range_rel', native.rng, model.rng, max(abs(model.rng), 1.0))
    d.add(prefix + 'speed', native.spd, model.spd)
    d.add(prefix + 'az_rate', native.az_rate, model.az_rate)
    d.add(prefix + 'el_rate', native.el_rate, model.el_rate)
    d.add(prefix + 'range_rate', native.rng_rate, model.rng_rate)
    d.add(prefix + 'speed_rate', native.spd_rate, model.spd_rate)
    d.add(prefix + 'time', native.time, model.time)
    d.add(prefix + 'coasted', native.coasted, model.coasted)
    d.add(prefix + 'pose', list(native.pos) + list(native.quat) + list(native.vel), list(model.pos) + list(model.quat) + list(model.vel), 1.0)


# ---- checks -----------------------------------------------------------

def check_point(e, rng, n):
    """1436af3c0"""
    d = Diff()
    for _ in range(n):
        e.reset_heap()
        pos, q, vel = rand_pose(rng)
        az, el = rng.uniform(-1.3, 1.3), rng.uniform(-1.1, 1.1)
        r, s = rng.uniform(100, 90000), rng.uniform(-900, 900)
        pose, rec, op, osp = e.alloc(0x40), e.alloc(REC), e.alloc(16), e.alloc(16)
        e.wf(pose, *pos, *q, *vel)
        e.wf(rec + 4, az, el)
        e.wf(rec + 0x14, r, s)
        e.call(0x1436af3c0, [pose, rec, op, osp])
        mp, ms = M.point_of(pos, q, vel, az, el, r, s)
        d.add('point_rel', e.rf(op, 3), mp, r)
        d.add('speed', e.rf(osp), ms)
    return d.worst


def check_state(e, rng, n):
    """1436bff30"""
    d = Diff()
    for _ in range(n):
        e.reset_heap()
        r = rand_record(rng)
        rec, op, ov, osp, ort = e.alloc(REC), e.alloc(16), e.alloc(16), e.alloc(16), e.alloc(16)
        put_record(e, rec, r)
        e.call(0x1436bff30, [rec, op, ov, osp, ort])
        mp, mv, ms, mr = M.state_of(r)
        d.add('point_rel', e.rf(op, 3), mp, r.rng)
        d.add('velocity', e.rf(ov, 3), mv)
        d.add('speed', e.rf(osp), ms)
        d.add('speed_rate', e.rf(ort), mr)
    return d.worst


def check_set(e, rng, n):
    """1436afa70"""
    d = Diff()
    for _ in range(n):
        e.reset_heap()
        r = rand_record(rng)
        p, v, s, rt = M.state_of(rand_record(rng))
        p = r.pos + (p - p) + M.qrot(rand_quat(rng), np.array([rng.uniform(500, 60000), 0, 0]))
        rec, ap, av = e.alloc(REC), e.alloc(16), e.alloc(16)
        put_record(e, rec, r)
        e.wf(ap, *p)
        e.wf(av, *v)
        e.call(0x1436afa70, [ap, av, ('f', s), ('f', rt), rec])
        m = r.copy()
        M.set_from_world(m, p, v, s, rt)
        record_diff(d, get_record(e, rec), m)
    return d.worst


def check_coast(e, rng, n):
    """1436bfe50"""
    d = Diff()
    for _ in range(n):
        e.reset_heap()
        r = rand_record(rng)
        dt = float(rng.uniform(0.0, 0.5))
        pos, q, vel = r.pos + r.vel * dt + rng.uniform(-2, 2, 3), rand_quat(rng), r.vel + rng.uniform(-5, 5, 3)
        rec, pose = e.alloc(REC), e.alloc(0x40)
        put_record(e, rec, r)
        e.wf(pose, *pos, *q, *vel)
        e.call(0x1436bfe50, [pose, ('f', r.time + dt), rec])
        m = r.copy()
        M.coast(m, float(np.float32(r.time + dt)), np.float32(pos), tuple(np.float32(q)), np.float32(vel))
        record_diff(d, get_record(e, rec), m)
    return d.worst


def rand_filter(rng, scale):
    """A filter block as 143695cb0 stores it; `scale` sets the size of the limits."""
    lo = float(rng.uniform(0.2, 3.0)) * scale
    return [float(rng.uniform(0.1, 0.95)), float(rng.uniform(0.01, 0.4)), float(rng.choice([0.0, 1.0, 10.0, 48.0])),
            float(rng.uniform(0, 1.5)), lo, lo * float(rng.uniform(1, 3)),
            float(rng.uniform(0, 1.5)), lo * 2, lo * 2 * float(rng.uniform(1, 3)), float(rng.choice([0.0, 0.5, 1.0, 2.0]))]


def f32(v):
    return float(np.float32(v))


def check_filter(e, rng, n):
    """1436beb60"""
    d = Diff()
    counts = {'accepted': 0, 'rejected': 0, 'started': 0, 'decision_differs': 0}
    for case in range(n):
        e.reset_heap()
        r = rand_record(rng)
        r.rng = float(rng.uniform(2000, 60000))
        r.rejected = int(rng.integers(0, 2))
        r.err = rng.uniform(-1, 1, 3) * np.array([0.004, 0.004, 60.0])
        if case % 7 == 0:
            r.start = M.HUGE
        dt = float(rng.uniform(0.01, 0.6))
        # a measurement of the tracked object: its state carried forward, plus a disturbance
        tp, tv, ts, trate = M.state_of(r)
        k = float(rng.choice([0.0, 0.3, 1.0, 4.0, 30.0]))
        tp = tp + tv * dt + rng.normal(size=3) * k
        ts = ts + trate * dt + float(rng.normal()) * k * 0.5
        mpos, mq, mvel = r.pos + r.vel * dt, rand_quat(rng), r.vel + rng.uniform(-3, 3, 3)
        h = M.Record()
        h.pos, h.quat, h.vel = mpos, mq, mvel
        M.set_from_world(h, tp, tv, ts, 0.0)
        err = rng.uniform(-1, 1, 3) * np.array([0.004, 0.004, 60.0])
        m = M.Measurement(head=f32(rng.uniform(0, 1)), az=f32(h.az), el=f32(h.el), w0=0.01, w1=0.02, rng=f32(h.rng), spd=f32(h.spd),
                          ident=int(rng.integers(1, 1000)), time=f32(r.time + dt), cls=1, err=np.float32(err).astype(float),
                          pos=np.float32(mpos).astype(float), quat=tuple(float(np.float32(x)) for x in mq), vel=np.float32(mvel).astype(float))
        npos, nq, nvel = mpos + rng.uniform(-1, 1, 3), rand_quat(rng), mvel
        now = (np.float32(npos).astype(float), tuple(float(np.float32(x)) for x in nq), np.float32(nvel).astype(float))
        dir_f, dist_f, dop_f = rand_filter(rng, 0.05), rand_filter(rng, 300.0), rand_filter(rng, 60.0)
        comp, interp = int(rng.integers(0, 2)), int(rng.integers(0, 2))
        if case % 3:
            comp, interp = 1, 1                      # the installed setting
        e.wb(0x14805fee0, interp)
        e.wb(0x14805fee1, comp)
        rec, am, ae, apm, apn = e.alloc(REC), e.alloc(0x40), e.alloc(16), e.alloc(0x40), e.alloc(0x40)
        fd, fr, fs = e.alloc(0x30), e.alloc(0x30), e.alloc(0x30)
        put_record(e, rec, r)
        e.wf(am, m.head, m.az, m.el, m.w0, m.w1, m.rng, m.spd)
        e.wu(am + 0x28, m.ident)
        e.wf(am + 0x2c, m.time)
        e.wb(am + 0x30, m.cls)
        e.wf(ae, *m.err)
        e.wf(apm, *m.pos, *m.quat, *m.vel)
        e.wf(apn, *now[0], *now[1], *now[2])
        e.wf(fd, *dir_f)
        e.wf(fr, *dist_f)
        e.wf(fs, *dop_f)
        rax, _ = e.call(0x1436beb60, [am, ae, apm, apn, rec, fd, fr, fs])
        native_ok = bool(rax & 0xff)
        native = get_record(e, rec)
        model = get_record_copy(r)
        started = m.time <= model.start
        ok = M.update(model, m, now, [f32(x) for x in dir_f], [f32(x) for x in dist_f], [f32(x) for x in dop_f],
                      compensate=bool(comp), interpolate=bool(interp))
        if ok != native_ok:
            counts['decision_differs'] += 1
            continue
        counts['started' if started else 'accepted' if ok else 'rejected'] += 1
        record_diff(d, native, model)
        d.add('rejected_flag', native.rejected, model.rejected)
        d.add('ident', native.ident, model.ident)
        d.add('start', native.start, model.start)
        d.add('errors', native.err, model.err)
    out = dict(d.worst)
    out.update(counts)
    return out


def get_record_copy(r):
    """The record as the game holds it: single precision."""
    c = r.copy()
    for k in ('az', 'el', 'w0', 'w1', 'rng', 'spd', 'time', 'start', 'coasted', 'az_rate', 'el_rate', 'rng_rate', 'spd_rate', 'head'):
        setattr(c, k, f32(getattr(c, k)))
    c.pos, c.vel, c.err = np.float32(c.pos).astype(float), np.float32(c.vel).astype(float), np.float32(c.err).astype(float)
    c.quat = tuple(f32(x) for x in c.quat)
    return c


PAT = 0x68


def put_pattern(e, a, p):
    e.write(a, bytes(PAT))
    e.wu(a, p.type)
    e.wf(a + 4, p.az_min, p.el_min, p.az_max, p.el_max, p.yaw_stab, p.pitch_stab, p.roll_stab)
    e.wb(a + 0x20, int(p.pitch_mandatory))
    e.wu(a + 0x28, len(p.phase_shift))
    e.wf(a + 0x2c, *p.phase_shift)
    if p.type == 2:
        e.wf(a + 0x40, p.bar_height)
        e.wu(a + 0x44, p.bars)
        e.wb(a + 0x48, int(p.row_major), int(p.bars_one_way), 0, 0, int(p.smooth_major))
    else:
        e.wf(a + 0x40, p.width, p.bar_height)
        e.wu(a + 0x48, p.bars)
        e.wb(a + 0x4c, int(p.row_major), int(p.bars_one_way), 0, 0, int(p.smooth_major))
    e.wf(a + 0x54, p.period, 1.0 / p.period if p.period else 0.0, p.center_elevation)


def rand_pattern(rng, kind=None):
    p = M.Pattern()
    p.type = int(rng.integers(0, 4)) if kind is None else kind
    p.az_min, p.az_max = -float(rng.uniform(0.3, 1.4)), float(rng.uniform(0.3, 1.4))
    p.el_min, p.el_max = -float(rng.uniform(0.2, 1.0)), float(rng.uniform(0.2, 1.1))
    p.yaw_stab = float(rng.choice([0.0, 0.0, 0.0, 30.0, 120.0]))
    p.pitch_stab = float(rng.choice([0.0, 10.0, 45.0, 60.0, 85.0]))
    p.roll_stab = float(rng.choice([0.0, 30.0, 90.0, 120.0, 180.0]))
    p.pitch_mandatory = bool(rng.integers(0, 2))
    p.width = float(rng.uniform(0.03, 1.2))
    p.bar_height = float(rng.uniform(0.01, 0.15))
    p.bars = int(rng.integers(1, 9))
    p.row_major = bool(rng.integers(0, 4) > 0)
    p.bars_one_way = bool(rng.integers(0, 2))
    p.smooth_major = bool(rng.integers(0, 4) == 0)
    p.center_elevation = float(rng.choice([0.0, 0.0, 0.1, -0.2, 0.4]))
    p.period = float(rng.uniform(0.3, 6.0))
    return p


def quat_diff(a, b):
    a, b = np.asarray(a, float), np.asarray(b, float)
    return float(min(np.max(np.abs(a - b)), np.max(np.abs(a + b))))


def check_frame(e, rng, n):
    """1436a7110"""
    d = Diff()
    for _ in range(n):
        e.reset_heap()
        p = rand_pattern(rng)
        h, pi_, r = float(rng.uniform(-3.1, 3.1)), float(rng.uniform(-1.35, 1.35)), float(rng.uniform(-3.1, 3.1))
        q = M.euler_quat(h, pi_, r)
        centre = (float(rng.uniform(-0.6, 0.6)), float(rng.uniform(-0.4, 0.4)))
        toggle, flag = int(rng.integers(0, 2)), int(rng.integers(0, 2))
        aq, ap, ac, oq, ol = e.alloc(16), e.alloc(PAT), e.alloc(8), e.alloc(16), e.alloc(16)
        e.wf(aq, *q)
        put_pattern(e, ap, p)
        e.wf(ac, *centre)
        e.call(0x1436a7110, [aq, ap, ac, toggle, flag, ('f', 0.0), oq, ol])
        mq, mo = M.frame_of(q, p, centre, toggle, flag)
        d.worst['quaternion'] = max(d.worst.get('quaternion', 0.0), quat_diff(e.rf(oq, 4), mq))
        d.add('removed_yaw_pitch', e.rf(ol, 2), mo)
    return d.worst


def check_clamp(e, rng, n):
    """1436af190, 1436a79e0"""
    d = Diff()
    for _ in range(n):
        e.reset_heap()
        p = rand_pattern(rng)
        off = (float(rng.uniform(-0.5, 0.5)), float(rng.uniform(-0.5, 0.5)))
        centre = (float(rng.uniform(-3.0, 3.0)), float(rng.uniform(-1.5, 1.5)))
        ao, ap, ac = e.alloc(8), e.alloc(PAT), e.alloc(8)
        e.wf(ao, *off)
        put_pattern(e, ap, p)
        e.wf(ac, *centre)
        e.call(0x1436af190, [ao, ap, ac])
        d.add('centre', e.rf(ac, 2), M.clamp_centre(off, p, centre))
        e.wf(ac, *centre)
        e.call(0x1436a79e0, [ao, ap, ac])
        d.add('direction', e.rf(ac, 2), M.clamp_direction(off, p, centre))
    return d.worst


def check_beam(e, rng, n):
    """1436a5e90, 1436a6370"""
    d = Diff()
    for i in range(n):
        e.reset_heap()
        p = rand_pattern(rng, kind=int(rng.choice([0, 1, 1, 1, 3])))
        centre = (float(rng.uniform(-0.8, 0.8)), float(rng.uniform(-0.5, 0.5)))
        phase, frame = float(rng.uniform(0, 1)), int(rng.integers(0, 6))
        ap, ac, ob = e.alloc(PAT), e.alloc(8), e.alloc(16)
        put_pattern(e, ap, p)
        e.wf(ac, *centre)
        rax, _ = e.call(0x1436a5e90, [ap, ac, ('f', phase), frame])
        native = struct.unpack('<2f', struct.pack('<Q', rax))
        d.add('direction_type%d' % p.type, native, M.beam_direction(p, centre, f32(phase), frame))
        pb = float(rng.uniform(phase, min(1.0, phase + rng.choice([0.02, 0.2, 1.0]))))
        fb = frame + int(rng.integers(0, 2))
        e.call(0x1436a6370, [ob, ap, ac, ('f', phase), frame, ('f', pb), fb])
        d.add('box_type%d' % p.type, e.rf(ob, 4), M.beam_box(p, centre, f32(phase), frame, f32(pb), fb))
    return d.worst


def check_phase(e, rng, n):
    """1436aab40"""
    d = Diff()
    for i in range(n):
        e.reset_heap()
        p = rand_pattern(rng, kind=int(rng.choice([1, 1, 1, 3])))
        centre = (float(rng.uniform(-0.8, 0.8)), float(rng.uniform(-0.5, 0.5)))
        frame = int(rng.integers(0, 6))
        if i % 2:
            direction = M.beam_direction(p, centre, float(rng.uniform(0.01, 0.99)), frame)
        else:
            direction = (centre[0] + float(rng.uniform(-1.3, 1.3)), centre[1] + float(rng.uniform(-0.8, 0.8)))
        ad, ap, ac = e.alloc(8), e.alloc(PAT), e.alloc(8)
        e.wf(ad, *direction)
        put_pattern(e, ap, p)
        e.wf(ac, *centre)
        native = e.call(0x1436aab40, [ad, ap, ac, frame])[1]
        model = M.raster_phase(p, tuple(f32(x) for x in centre), tuple(f32(x) for x in direction), frame)
        key = 'phase_type%d_%s' % (p.type, 'on_path' if i % 2 else 'anywhere')
        d.worst[key] = max(d.worst.get(key, 0.0), abs(native - model))
    return d.worst


CHECKS = {'frame': check_frame, 'phase': check_phase, 'clamp': check_clamp, 'beam': check_beam, 'point': check_point, 'state': check_state, 'set': check_set, 'coast': check_coast, 'filter': check_filter}


def main():
    args = sys.argv[1:]
    n, seed, out = 200, 1, None
    names = []
    i = 0
    while i < len(args):
        if args[i] == '--n':
            n = int(args[i + 1]); i += 2
        elif args[i] == '--seed':
            seed = int(args[i + 1]); i += 2
        elif args[i] == '--json':
            out = args[i + 1]; i += 2
        else:
            names.append(args[i]); i += 1
    e = Emu()
    result = {}
    for name in names or list(CHECKS):
        rng = np.random.default_rng(seed)
        result[name] = CHECKS[name](e, rng, n)
        print(name, CHECKS[name].__doc__, {k: float('%.3g' % v) for k, v in result[name].items()})
    if out:
        Path(out).parent.mkdir(parents=True, exist_ok=True)
        Path(out).write_text(json.dumps({'cases': n, 'seed': seed, 'largest_difference': result}, indent=1))


if __name__ == '__main__':
    main()
