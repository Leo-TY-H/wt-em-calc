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


class Rig:
    """A radar instance, its config and a frame argument laid out in emulator memory.

    Only what the tested actions read is filled in. World services the actions reach
    for (the owner object, the unit registry) are replaced by fixed answers.
    """
    INTERPRETER = 0x1436b1170

    def __init__(self, e, human=1, owner_flag=0, owner_methods=None):
        self.e = e
        e.reset_heap()
        self.radar = e.alloc(0x8800)
        self.config = e.alloc(0x400)
        self.patterns = e.alloc(PAT * 4)
        self.transceivers = e.alloc(0x150 * 2)
        self.signals = e.alloc(0x9c * 2)
        e.wq(self.radar + 0x38, self.config)
        e.wq(self.config + 8, self.transceivers)
        e.wq(self.config + 0x20, self.patterns)
        e.wq(self.config + 0x38, self.signals)
        e.wu(self.config + 0x1a8, 0xffffffff)
        airborne = e.alloc(8)
        e.wb(airborne, 1)
        e.wq(self.radar + 8, airborne)
        for off in (0x40, 0x50, 0x54, 0x60, 0x6738, 0x8558, 0x5588, 0x5598, 0x55a4):
            e.wu(self.radar + off, 0xffffffff)
        methods = {0x10: lambda emu: human}
        methods.update(owner_methods or {})
        owner = e.vtable(methods)
        getter = e.vtable({0x40: lambda emu: owner})
        holder = e.alloc(16)
        e.wq(holder, getter)
        self.ctx = e.alloc(0x40)
        e.wu(self.ctx, 5)
        e.wq(self.ctx + 8, holder)
        e.wq(self.ctx + 0x10, e.alloc(0x80))
        e.wb(e.answer_with_byte(0x14067b8d0), owner_flag & 1)          # owner flag service: fixed answer
        self.frame = e.alloc(0x140)
        e.wq(self.frame + 8, self.ctx)
        self.action = e.alloc(0xc0)
        self.insert = e.alloc(8)

    def tracks(self, records, active=-1):
        e = self.e
        e.wu(self.radar + 0x55b0, len(records))
        for i, r in enumerate(records):
            a = self.radar + 0x55b4 + i * REC
            put_record(e, a, r)
            e.wb(a + 0x88, i + 1)
            e.wq(self.radar + 0x8358 + i * 8, a)
        e.wu(self.radar + 0x8350, len(records))
        e.wu(self.radar + 0x7548, 0)
        e.wb(self.radar + 0x55ac, len(records))
        e.wu(self.radar + 0x6738, active)

    def read_tracks(self):
        e = self.e
        return [get_record(e, self.radar + 0x55b4 + i * REC) for i in range(e.ru(self.radar + 0x55b0))]

    def run(self, action_id):
        e = self.e
        e.wu(self.action, action_id)
        e.wu(self.insert, e.ru(self.radar + 0xc8))
        e.call(self.INTERPRETER, [self.radar, self.ctx, self.action, self.insert, self.frame])

    def events(self):
        e = self.e
        return [e.ru(self.radar + 0xd0 + i * 0xa8) for i in range(e.ru(self.radar + 0xc8))]


def check_tws(e, rng, n):
    """action 0x16 (gate matching) through the interpreter 1436b1170"""
    d = Diff()
    counts = {'matched': 0, 'new_track': 0, 'no_track': 0, 'choice_differs': 0}
    e.wb(0x147b26270, 1)                       # gate matching for a human-flown radar
    e.wf(0x14805fec0, 9.0)                     # targetMatchingMinDist, stored squared
    e.wb(0x14805fee0, 1)
    e.wb(0x14805fee1, 1)
    for case in range(n):
        rig = Rig(e)
        normalize = int(rng.integers(0, 2))
        e.wb(0x14805fec4, normalize)
        pat = rand_pattern(rng, kind=1)
        pat.yaw_stab = 0.0
        use_pattern = bool(rng.integers(0, 2))
        if use_pattern:
            put_pattern(e, rig.patterns, pat)
            e.wu(rig.radar + 0x54, 0)
        centre = (float(rng.uniform(-0.3, 0.3)), float(rng.uniform(-0.2, 0.2)))
        e.wf(rig.radar + 0x553c, *centre)
        t = float(rng.uniform(100, 400))
        pos, quat, vel = rand_pose(rng)
        quat = M.euler_quat(float(rng.uniform(-3, 3)), float(rng.uniform(-0.5, 0.5)), float(rng.uniform(-1, 1)))
        frame_quat = M.frame_of(quat, pat, centre, 0, 0)[0] if use_pattern else quat
        pose = (np.float32(pos).astype(float), tuple(f32(x) for x in frame_quat), np.float32(vel).astype(float))
        # tracks: targets seen from this radar a little earlier
        recs = []
        for i in range(int(rng.integers(0, 6))):
            r = M.Record()
            age = float(rng.uniform(0.02, 3.0))
            r.pos, r.quat, r.vel = pos - vel * age, tuple(pose[1]), vel.copy()
            target = pos + M.qrot(pose[1], np.array([rng.uniform(3000, 40000), rng.uniform(-3000, 3000), rng.uniform(-8000, 8000)]))
            tv = rng.uniform(-300, 300, 3)
            M.set_from_world(r, target, tv, float(rng.uniform(-300, 300)), float(rng.uniform(-10, 10)))
            r.time = t - age
            r.start = r.time - float(rng.uniform(0, 6))
            r.coasted = float(rng.choice([0.0, 0.0, age * 0.5]))
            r.ident = 100 + i
            recs.append(get_record_copy(r))
        rig.tracks(recs)
        # a detection: near one of the tracks, or somewhere else
        if recs and rng.integers(0, 4):
            src = recs[int(rng.integers(0, len(recs)))]
            tp, tv, ts, _ = M.state_of(src)
            dt = t - src.time
            spread = float(rng.choice([5.0, 20.0, 200.0, 1500.0]))
            tp = tp + tv * dt + rng.normal(size=3) * spread
            ts = ts + float(rng.normal()) * float(rng.choice([2.0, 5.0, 60.0, 400.0]))
        else:
            tp = pos + M.qrot(pose[1], np.array([rng.uniform(3000, 40000), rng.uniform(-3000, 3000), rng.uniform(-8000, 8000)]))
            ts = float(rng.uniform(-300, 300))
        h = M.Record()
        h.pos, h.quat, h.vel = pose
        M.set_from_world(h, tp, np.zeros(3), ts, 0.0)
        m = M.Measurement(head=0.5, az=f32(h.az), el=f32(h.el), w0=f32(0.01), w1=f32(0.02), rng=f32(h.rng), spd=f32(h.spd), ident=int(rng.integers(1, 99)),
                          time=f32(t), cls=1, err=np.zeros(3), pos=pose[0], quat=pose[1], vel=pose[2])
        params = M.MatchParams(limit=32,
                               time_limits=(f32(rng.uniform(0.001, 1.0)), f32(rng.choice([2.0, 6.0, M.HUGE]))),
                               pos_gate_time_initial=(f32(rng.uniform(1, 3)), f32(rng.uniform(3.5, 6))),
                               pos_gate_range_initial=f32(rng.choice([0.0, 800.0, 1800.0])),
                               pos_gate_max_time=f32(rng.uniform(1, 3)),
                               pos_gate_range=(0.0, f32(rng.uniform(200, 1500))),
                               doppler_gate_max_time=f32(rng.uniform(1, 3)),
                               doppler_gate_range=(0.0, f32(rng.uniform(50, 500))))
        dir_f, dist_f, dop_f = ([f32(x) for x in rand_filter(rng, s)] for s in (0.05, 300.0, 60.0))
        a, f = rig.action, rig.frame
        e.wu(a + 4, params.limit)
        e.wb(a + 8, 0, 0)
        e.wf(a + 0xc, *params.time_limits)
        ti0, ti1 = params.pos_gate_time_initial
        e.wf(a + 0x14, ti0, 1.0 / ti0, 1.0 / (ti1 - ti0), params.pos_gate_range_initial, 1.0 / params.pos_gate_max_time,
             *params.pos_gate_range, 1.0 / params.doppler_gate_max_time, *params.doppler_gate_range)
        e.wb(a + 0x3c, 0)
        e.wf(a + 0x40, *dir_f)
        e.wf(a + 0x68, *dist_f)
        e.wf(a + 0x90, *dop_f)
        e.wu(a + 0xb8, 0xffffffff)
        e.wf(f, t - 1.0 / 48, t)
        e.wf(f + 0x7c, *pose[0], *quat, *pose[2], 0.0, m.time)     # pose of the detection, owner rotation
        e.wu(f + 0xb4, 0 if use_pattern else 0xffffffff)
        e.wu(f + 0xc0, m.ident)
        e.wb(f + 0xc4, m.cls)
        e.wu(f + 0xc8, 3)
        e.wf(f + 0xcc, m.head, m.az, m.el, m.w0, m.w1, m.rng, m.spd)
        e.wf(f + 0xf4, 0.0, 0.0, 0.0)
        e.wu(f + 0x100, 0xffffffff)
        rig.run(0x16)
        native = rig.read_tracks()
        # the model
        model = [r.copy() for r in recs]
        point, sp = M.point_of(pose[0], pose[1], pose[2], m.az, m.el, m.rng, m.spd)
        period = f32(pat.period) if (normalize and use_pattern) else None
        idx = M.match_gates(model, point, sp, f32(t), params, 9.0, period)
        if idx < 0:
            model.append(M.Record())
            idx = len(model) - 1
            kind = 'new_track'
        else:
            kind = 'matched'
        if not M.update(model[idx], m, pose, dir_f, dist_f, dop_f):
            M.coast(model[idx], f32(t), *pose)
        if len(native) != len(model) or [r.ident for r in native] != [r.ident for r in model]:
            counts['choice_differs'] += 1
            continue
        counts[kind] += 1
        for nr, mr in zip(native, model):
            record_diff(d, nr, mr)
    out = dict(d.worst)
    out.update(counts)
    return out


def check_illumination(e, rng, n):
    """actions 0x2e, 0x2f, 0x30 through the interpreter"""
    mism = {'state_differs': 0, 'steps': 0, 'on_steps': 0}
    for case in range(max(1, n // 20)):
        rig = Rig(e)
        cfg_index = int(rng.choice([-1, 0, 2]))
        e.wu(rig.config + 0x1a8, cfg_index)
        st = M.Illumination()
        t = f32(rng.uniform(10, 100))
        for step in range(40):
            t = f32(t + float(rng.choice([1.0 / 48, 0.5, 3.0, 12.0, 25.0])))
            e.wf(rig.frame, t - 1.0 / 48, t)
            kind = int(rng.choice([0x2e, 0x2f, 0x30, 0x30, 0x30]))
            flag, tx = int(rng.integers(0, 2)), int(rng.choice([-1, 1]))
            e.write(rig.action, bytes(0xc0))
            if kind == 0x2e:
                e.wb(rig.action + 4, flag)
                e.wu(rig.action + 8, tx)
                st.set(cfg_index, flag, tx)
            elif kind == 0x2f:
                time_out = f32(rng.choice([5.0, 20.0, 60.0]))
                e.wf(rig.action + 4, time_out)
                st.set_timeout(t, time_out)
            else:
                pause = f32(rng.choice([2.0, 20.0, 30.0]))
                e.wb(rig.action + 4, flag)
                e.wu(rig.action + 8, tx)
                e.wf(rig.action + 0xc, pause)
                st.check(cfg_index, t, flag, tx, pause)
            rig.run(kind)
            native = (e.rb(rig.radar + 0x5594), struct.unpack('<i', e.read(rig.radar + 0x5598, 4))[0],
                      e.rf(rig.radar + 0x559c), e.rf(rig.radar + 0x55a0))
            mism['steps'] += 1
            mism['on_steps'] += int(st.on())
            if native[:2] != (st.flag, st.index) or abs(native[2] - st.timeout) > 1e-4 or abs(native[3] - st.last) > 1e-4:
                mism['state_differs'] += 1
    return mism


def check_clear(e, rng, n):
    """action 0x14 through the interpreter"""
    out = {'differs': 0, 'cases': 0, 'with_event': 0, 'tracks_removed': 0}
    for case in range(n):
        rig = Rig(e)
        t = f32(rng.uniform(100, 400))
        recs = []
        for i in range(int(rng.integers(0, 7))):
            r = rand_record(rng)
            r.time = t - float(rng.choice([0.0, 0.02, 1.0, 4.0]))
            r.coasted = float(rng.choice([0.0, 0.5, 2.5, 5.0]))
            r.az_rate, r.el_rate = (float(x) for x in rng.choice([0.0, 0.3, -0.9, 1.4], 2))
            r.ident = 50 + i
            recs.append(get_record_copy(r))
        active = int(rng.integers(-1, len(recs))) if recs else -1
        selected = int(rng.choice([-1] + [r.ident for r in recs]))
        rig.tracks(recs, active)
        e.wu(rig.radar + 0x8558, selected)
        time_out = f32(rng.choice([-1.0, 3.0, 3.0, 4.0, 12.0]))
        lim = f32(rng.choice([1.0, 1.0, M.HUGE]))
        e.wf(rig.action + 4, time_out, lim)
        e.wf(rig.frame, t - 1.0 / 48, t)
        rig.run(0x14)
        native = ([r.ident for r in rig.read_tracks()], struct.unpack('<i', e.read(rig.radar + 0x6738, 4))[0],
                  struct.unpack('<i', e.read(rig.radar + 0x8558, 4))[0], 9 in rig.events())
        mt, ma, ms, mev = M.clear_tracks(recs, active, selected, t, time_out, lim)
        model = ([r.ident for r in mt], ma, ms, mev)
        out['cases'] += 1
        out['with_event'] += int(mev)
        out['tracks_removed'] += len(recs) - len(mt)
        if native != model:
            out['differs'] += 1
    return out


def check_brightness(e, rng, n):
    """display test of action 2: instructions 1436b969d..1436b9763 with the kernel sums supplied"""
    from unicorn import x86_const as X
    d = Diff()
    out = {'decision_differs': 0, 'detected': 0, 'cases': 0}
    stack = 0x7ffd00000000 + 0x200000
    for case in range(n):
        e.reset_heap()
        sig, trans, act = e.alloc(0x9c), e.alloc(0x150), e.alloc(0xc0)
        d0, d1 = f32(rng.choice([40.0, 40.0, 30.0, 60.0])), f32(rng.choice([3.0, 15.0, 6.0]))
        top, ex, g = f32(2.0 ** (d0 * 0.332192808)), f32(d1 / d0), f32(1.0 / (2.0 ** (d1 * 0.332192808) - 1.0))
        e.wf(sig + 4, top, ex, g)
        s_min = f32(10 ** rng.uniform(-14, -9))
        e.wf(trans + 0x88, s_min)
        rm4 = f32(rng.choice([1.0, 1.0, 0.5, 2.0]))
        e.wf(act + 0x20, rm4)
        S = f32(s_min * 10 ** rng.uniform(-1, 5))
        C = f32(rng.choice([0.0, 0.0, 1.0]) * s_min * 10 ** rng.uniform(-1, 5))
        I = f32(rng.choice([0.0, 1.0]) * s_min * 10 ** rng.uniform(-2, 2))
        e.wf(stack + 0x604, S, C, I)
        e.wq(stack + 0xa0, trans)
        e.wq(stack + 0xb0, act)
        m = e.m
        m.reg_write(X.UC_X86_REG_RSP, stack)
        m.reg_write(X.UC_X86_REG_RBP, sig)
        m.reg_write(X.UC_X86_REG_XMM12, struct.unpack('<I', struct.pack('<f', 1.0))[0])
        m.reg_write(X.UC_X86_REG_XMM15, struct.unpack('<I', struct.pack('<f', 1.5))[0])
        m.reg_write(X.UC_X86_REG_MXCSR, 0x1f80)
        e.touch(0x1436b969d, 0x100)
        m.emu_start(0x1436b969d, 0x1436b975f, count=200000)
        nb = struct.unpack('<f', struct.pack('<I', m.reg_read(X.UC_X86_REG_XMM13) & 0xffffffff))[0]
        nc = struct.unpack('<f', struct.pack('<I', m.reg_read(X.UC_X86_REG_XMM9) & 0xffffffff))[0]
        mb, mc, det = M.brightness(S, C, I, s_min, rm4, d0, d1)
        d.add('signal_brightness', nb, mb, max(1.0, abs(mb)))
        d.add('clutter_brightness_x1.5', nc, mc, max(1.0, abs(mc)))
        out['cases'] += 1
        out['detected'] += int(det)
        if (nb > nc) != det and abs(nb - nc) > 1e-5:
            out['decision_differs'] += 1
    res = dict(d.worst)
    res.update(out)
    return res


def check_steps(e, rng, n):
    """sensor scheduler 1430fbf30"""
    out = {'differs': 0, 'cases': 0, 'steps_max': 0, 'backlog_dropped': 0}
    for case in range(n):
        e.reset_heap()
        calls = []
        sensor = e.vtable({0x70: lambda emu: calls.append((emu.farg(2), emu.farg(3))) or 0})
        arr = e.alloc(16)
        e.wq(arr, sensor)
        cont = e.alloc(0x100)
        e.wq(cont + 0x50, arr)
        e.wu(cont + 0x58, 1)
        holder = e.alloc(16)
        ctx = e.alloc(0x40)
        e.wq(ctx + 8, holder)
        last = f32(rng.uniform(10, 2000))
        now = f32(last + float(rng.choice([-0.1, 0.0, 0.004, 1.0 / 60, 1.0 / 48, 1.0 / 30, 0.05, 0.11, 0.3, 2.0])))
        e.wf(cont + 0xd0, last)
        step = f32(1.0 / 48)
        e.call(0x1430fbf30, [cont, ctx, ('f', now), ('f', step)])
        native_last = e.rf(cont + 0xd0)
        # the model, in single precision like the game
        m_last, steps = np.float32(min(last, now)), []
        while len(steps) < 5 and np.float32(m_last + np.float32(step)) <= np.float32(now):
            nxt = np.float32(m_last + np.float32(step))
            steps.append((float(m_last), float(nxt)))
            m_last = nxt
        dropped = np.float32(m_last + np.float32(step)) < np.float32(now)
        if dropped:
            m_last = np.float32(now)
        out['cases'] += 1
        out['steps_max'] = max(out['steps_max'], len(calls))
        out['backlog_dropped'] += int(dropped)
        if [tuple(f32(x) for x in c) for c in calls] != [tuple(f32(x) for x in s) for s in steps] or native_last != float(m_last):
            out['differs'] += 1
    return out


def check_priority(e, rng, n):
    """eviction 1436be6a0 (score) and 1436be7c0 (victim)"""
    out = {'score_differs': 0, 'victim_differs': 0, 'cases': 0, 'evicted': 0}
    for case in range(n):
        rig = Rig(e)
        cfg, state = rig.config, rig.radar + 0x40
        prios = [f32(x) for x in rng.choice([0.0, 1.0, 2.0, 5.0], 4)]
        arr = e.alloc(32)
        e.wf(arr, *prios)
        e.wq(cfg + 0x2e8, arr)
        e.wu(cfg + 0x2f8, 4)
        enemy_p, notpass_p, weapon_p = f32(rng.choice([0.0, 1.0, 3.0])), f32(rng.choice([0.0, -10.0, -2.0])), f32(rng.choice([0.0, 100.0]))
        e.wf(cfg + 0x300, enemy_p, notpass_p, weapon_p)
        iff_signal = int(rng.integers(0, 2))
        e.wu(rig.radar + 0x60, 0)
        e.wb(rig.signals + 0x25, iff_signal)
        mask = int(rng.choice([0, 1, 2, 3]))
        e.wu(rig.radar + 0xa4, mask)
        eff = mask if iff_signal else 2

        def passes(enemy):
            return eff == 0 or ((not enemy or eff & 2) and (enemy or eff & 1))
        typ, enemy, cls = int(rng.integers(0, 5)), int(rng.integers(0, 2)), int(rng.integers(0, 4))
        native = e.call(0x1436be6a0, [state, cfg, typ, enemy, cls])[1]
        base = prios[typ] if typ < 4 else 0.0
        model = M.priority(base, enemy, False, passes(enemy), enemy_p, weapon_p, notpass_p)
        out['cases'] += 1
        if abs(native - model) > 1e-5:
            out['score_differs'] += 1
        recs, scores = [], []
        for i in range(int(rng.integers(1, 6))):
            r = get_record_copy(rand_record(rng))
            r.ident = 10 + i
            recs.append(r)
        active = int(rng.integers(-1, len(recs)))
        rig.tracks(recs, active)
        for i, r in enumerate(recs):
            a = rig.radar + 0x55b4 + i * REC
            ty, en, wp = int(rng.integers(0, 5)), int(rng.integers(0, 2)), int(rng.integers(0, 2))
            e.wu(a + 0x34, ty)
            e.wb(a + 0x30, en)
            e.wb(a + 0x89, wp)
            scores.append(M.priority(prios[ty] if ty < 4 else 0.0, en, wp, passes(en), enemy_p, weapon_p, notpass_p))
        threshold = f32(native)
        victim = e.call(0x1436be7c0, [state, cfg, ('f', threshold)])[0] & 0xffffffff
        victim = victim - (1 << 32) if victim & 0x80000000 else victim
        best, idx = M.HUGE, -1
        for i, s in enumerate(scores):
            if i != active and s < best:
                best, idx = s, i
        m_victim = idx if (idx >= 0 and best < threshold) else -1
        out['evicted'] += int(m_victim >= 0)
        if victim != m_victim:
            out['victim_differs'] += 1
    return out


def build_fsms(e, rig, fsms):
    """Lay out state machines in the game's own structures.

    fsms: list of {'templates': [[action, ...], ...], 'transitions': [dict(states=mask, to=int, events=mask,
    templates=[index, ...], actions=[action, ...])]}; an action is (id, {offset: ('b'|'u'|'f', value)}).
    """
    def action_bytes(act):
        buf = bytearray(0xbc)
        struct.pack_into('<I', buf, 0, act[0])
        for off, (kind, v) in act[1].items():
            struct.pack_into({'b': '<B', 'u': '<I', 'f': '<f'}[kind], buf, off, v)
        return bytes(buf)

    arr = e.alloc(0xf0 * len(fsms))
    run = e.alloc(0x20 * len(fsms))
    for i, fsm in enumerate(fsms):
        base = arr + 0xf0 * i
        tmpl = e.alloc(0x48 * max(1, len(fsm.get('templates', []))))
        for j, acts in enumerate(fsm.get('templates', [])):
            items, body = e.alloc(8 * len(acts) + 8), e.alloc(0xbc * len(acts) + 8)
            for k, act in enumerate(acts):
                e.wb(items + 8 * k, 0)
                e.wu(items + 8 * k + 4, k)
                e.write(body + 0xbc * k, action_bytes(act))
            e.wq(tmpl + 0x48 * j, items)
            e.wu(tmpl + 0x48 * j + 0x10, len(acts))
            e.wq(tmpl + 0x48 * j + 0x30, body)
            e.wu(tmpl + 0x48 * j + 0x40, len(acts))
        trs = e.alloc(0x48 * len(fsm['transitions']))
        for j, tr in enumerate(fsm['transitions']):
            a = trs + 0x48 * j
            e.wq(a, tr.get('states', 0))
            e.wu(a + 8, tr.get('to', -1))
            e.wq(a + 0x10, tr['events'])
            tl = tr.get('templates', [])
            lst = e.alloc(4 * len(tl) + 8)
            e.wu(lst, *tl) if tl else None
            e.wq(a + 0x18, lst)
            e.wu(a + 0x28, len(tl))
            acts = tr.get('actions', [])
            body = e.alloc(0xc0 * len(acts) + 8)
            for k, act in enumerate(acts):
                e.write(body + 0xc0 * k, action_bytes(act))
                e.wu(body + 0xc0 * k + 0xbc, 0xffffffff)
            e.wq(a + 0x30, body)
            e.wu(a + 0x40, len(acts))
        e.wq(base + 8, tmpl)
        e.wq(base + 0x20, trs)
        e.wu(base + 0x30, len(fsm['transitions']))
        e.wb(run + 0x20 * i, int(fsm.get('active', 1)))
        e.wu(run + 0x20 * i + 4, fsm.get('state', 0))
    e.wq(rig.config + 0x280, arr)
    e.wu(rig.config + 0x290, len(fsms))
    e.wu(rig.config + 0x298, 0xffffffff)
    e.wu(rig.config + 0x29c, 0xffffffff)
    e.wq(rig.radar + 0xb0, run)
    return run


def check_events(e, rng, n):
    """event dispatch 1436a3280 and the tick 1436a3580, against what the reading predicts"""
    ev = lambda *ids: sum(1 << i for i in ids)
    set_tr = lambda v: (5, {4: ('u', v)})
    set_sig = lambda v: (0xa, {4: ('u', v)})
    set_src = lambda v: (0xf, {4: ('u', v)})
    out = {}

    def dispatch(rig, event_type):
        rec = e.alloc(0xa8)
        e.wu(rec, event_type)
        e.wq(rec + 8, rig.ctx)
        e.call(0x1436a3280, [rig.radar, rig.ctx, rec, ('f', 10.0), ('f', 10.02), e.ru(rig.radar + 0xc8)])

    # 1. first matching transition only; state mask; stateTo; templates before actions; inactive machines skipped
    rig = Rig(e)
    run = build_fsms(e, rig, [
        {'state': 1, 'templates': [[set_src(9)]], 'transitions': [
            dict(states=ev(0), events=ev(7), actions=[set_tr(1)]),                 # wrong state
            dict(states=ev(1), events=ev(8), actions=[set_tr(2)]),                 # wrong event
            dict(states=ev(1, 2), events=ev(7), to=2, templates=[0], actions=[set_tr(3), set_src(4)]),
            dict(states=0, events=ev(7), actions=[set_tr(5)])]},                   # would also match
        {'active': 0, 'transitions': [dict(states=0, events=ev(7), actions=[set_sig(6)])]},
        {'state': 3, 'transitions': [dict(states=0, events=ev(7), to=4, actions=[set_sig(7)])]},
    ])
    dispatch(rig, 7)
    got = (e.ru(rig.radar + 0x50), e.ru(rig.radar + 0xa0), e.ru(rig.radar + 0x60), e.ru(run + 4), e.ru(run + 0x24), e.ru(run + 0x44))
    out['dispatch_rules'] = int(got == (3, 4, 7, 2, 0, 4))
    out['dispatch_got'] = list(got)

    # 2. event 0 (init) reaches inactive machines too
    rig = Rig(e)
    run = build_fsms(e, rig, [{'active': 0, 'transitions': [dict(states=0, events=ev(0), to=5, actions=[set_sig(2)])]}])
    dispatch(rig, 0)
    out['init_reaches_inactive'] = int((e.ru(rig.radar + 0x60), e.ru(run + 4)) == (2, 5))

    # 3. the tick: an event raised while the queue is drained is handled before the events already waiting
    def pose(emu):
        emu.wd(emu.arg(2), 0.0, 5000.0, 0.0)
        emu.wf(emu.arg(3), 200.0, 0.0, 0.0)
        emu.wf(emu.arg(4), 0.0, 0.0, 0.0, 1.0)
        return 0

    def rotation(emu):
        emu.wf(emu.arg(1), 0.0, 0.0, 0.0, 1.0)
        return 0

    rig = Rig(e, owner_methods={0x88: pose, 0x98: rotation, 0x30: lambda emu: 7})
    e.write(0x1436a3080, bytes([0x0f, 0x57, 0xc0, 0xc3]))          # radar altitude service: 0
    run = build_fsms(e, rig, [
        {'transitions': [dict(states=ev(0), events=ev(18), to=1, actions=[(0x14, {4: ('f', -1.0), 8: ('f', 1.0)})])]},
        {'transitions': [dict(states=ev(0), events=ev(9), to=1), dict(states=ev(0), events=ev(1), to=2),
                         dict(states=ev(1), events=ev(1), to=3), dict(states=ev(2), events=ev(9), to=4)]},
    ])
    rig.tracks([get_record_copy(rand_record(rng))])
    e.wb(rig.radar + 0x4d, 1)
    for i, kind in enumerate((18, 1)):
        e.wu(rig.radar + 0xd0 + i * 0xa8, kind)
        e.wq(rig.radar + 0xd0 + i * 0xa8 + 8, rig.ctx)
    e.wu(rig.radar + 0xc8, 2)
    e.call(0x1436a3580, [rig.radar, rig.ctx, ('f', 10.0), ('f', f32(10.0 + 1.0 / 48))])
    out['raised_event_handled_first'] = int(e.ru(run + 0x24) == 3)
    out['logger_state'] = e.ru(run + 0x24)
    out['tracks_left'] = e.ru(rig.radar + 0x55b0)
    out['queue_left'] = e.ru(rig.radar + 0xc8)
    return out


def check_track(e, rng, n):
    """single-target track through the interpreter: actions 0x15, 0x26, 0x27, 0x29, 0x2a, 0x17"""
    d = Diff()
    counts = {'accepted': 0, 'coasted_tracks': 0, 'started': 0, 'outcome_differs': 0}
    e.wb(0x14805fee0, 1)
    e.wb(0x14805fee1, 1)
    for case in range(n):
        attitude = [(0.0, 0.0, 0.0, 1.0)]
        rig = Rig(e, owner_flag=int(rng.integers(0, 2)),
                  owner_methods={0x98: lambda emu: emu.wf(emu.arg(1), *attitude[0]) or 0})
        flag = e.rb(e.answer_with_byte(0x14067b8d0))
        pat = rand_pattern(rng, kind=0)
        pat.yaw_stab = 0.0
        put_pattern(e, rig.patterns, pat)
        e.wu(rig.radar + 0x54, 0)
        toggle = int(rng.integers(0, 2))
        e.wb(rig.radar + 0x5544, toggle)
        centre = (float(rng.uniform(-0.3, 0.3)), float(rng.uniform(-0.2, 0.2)))
        e.wf(rig.radar + 0x553c, *centre)
        t = f32(rng.uniform(100, 400))
        pos, _, vel = rand_pose(rng)
        quat = M.euler_quat(float(rng.uniform(-3, 3)), float(rng.uniform(-0.6, 0.6)), float(rng.uniform(-1.2, 1.2)))
        quat = tuple(f32(x) for x in quat)
        attitude[0] = quat
        frame_quat = M.frame_of(quat, pat, tuple(f32(x) for x in centre), toggle, flag)[0]
        pose = (np.float32(pos).astype(float), tuple(f32(x) for x in frame_quat), np.float32(vel).astype(float))
        r = M.Record()
        age = float(rng.choice([1.0 / 48, 1.0 / 48, 0.1, 0.5]))
        r.pos, r.quat, r.vel = pos - vel * age, tuple(pose[1]), vel.copy()
        target = pos + M.qrot(pose[1], np.array([rng.uniform(3000, 40000), rng.uniform(-3000, 3000), rng.uniform(-8000, 8000)]))
        tv = rng.uniform(-300, 300, 3)
        M.set_from_world(r, target, tv, float(rng.uniform(-300, 300)), float(rng.uniform(-10, 10)))
        r.time, r.coasted, r.ident = t - age, float(rng.choice([0.0, 0.0, 0.3])), 77
        r.start = M.HUGE if case % 5 == 0 else r.time - float(rng.uniform(0, 6))
        rec = get_record_copy(r)
        rig.tracks([rec], active=0)
        tp, tv2, ts, _ = M.state_of(rec)
        k = float(rng.choice([0.0, 0.5, 5.0, 60.0]))
        tp = tp + tv2 * (t - rec.time) + rng.normal(size=3) * k
        ts = ts + float(rng.normal()) * k
        h = M.Record()
        h.pos, h.quat, h.vel = pose
        M.set_from_world(h, tp, np.zeros(3), ts, 0.0)
        err = np.float32(rng.uniform(-1, 1, 3) * np.array([0.003, 0.003, 40.0])).astype(float)
        m = M.Measurement(head=0.5, az=f32(h.az), el=f32(h.el), w0=f32(0.01), w1=f32(0.02), rng=f32(h.rng), spd=f32(h.spd), ident=int(rng.integers(1, 99)),
                          time=f32(t), cls=1, err=err, pos=pose[0], quat=pose[1], vel=pose[2])
        dir_f, dist_f, dop_f = ([f32(x) for x in rand_filter(rng, s)] for s in (0.05, 300.0, 60.0))
        a, f = rig.action, rig.frame
        e.wf(a + 4, *dir_f)
        e.wf(a + 0x2c, *dist_f)
        e.wf(a + 0x54, *dop_f)
        e.wf(f, t - 1.0 / 48, t)
        e.wf(f + 0x7c, *pose[0], *quat, *pose[2], 0.0, m.time)
        e.wu(f + 0xb4, 0)
        e.wu(f + 0xc0, m.ident)
        e.wb(f + 0xc4, m.cls)
        e.wu(f + 0xc8, 3)
        e.wf(f + 0xcc, m.head, m.az, m.el, m.w0, m.w1, m.rng, m.spd)
        e.wf(f + 0xf4, *m.err)
        e.wu(f + 0x100, 0xffffffff)
        rig.run(0x15)
        native = rig.read_tracks()[0]
        model = rec.copy()
        started = m.time <= model.start
        ok = M.update(model, m, pose, dir_f, dist_f, dop_f)
        if not ok:
            M.coast(model, f32(t), *pose)
        if native.rejected != model.rejected or native.ident != model.ident:
            counts['outcome_differs'] += 1
            continue
        counts['started' if started else 'accepted' if ok else 'coasted_tracks'] += 1
        record_diff(d, native, model)
        # centre and gates from the active track
        for act, off, src in ((0x26, 0x553c, 1), (0x27, 0x5540, 1), (0x29, 0x5548, 0), (0x2a, 0x5554, 0)):
            e.write(a, bytes(0xc0))
            e.wu(a + 4, src)
            rig.run(act)
        got = (e.rf(rig.radar + 0x553c), e.rf(rig.radar + 0x5540), e.rf(rig.radar + 0x5548), e.rf(rig.radar + 0x5554))
        # each action sets its angle, then keeps the zone inside the gimbal limits
        cm = (native.az, f32(centre[1]))
        cm = M.clamp_centre(M.frame_of(quat, pat, cm, toggle, flag)[1], pat, cm)
        cm = (cm[0], native.el)
        cm = M.clamp_centre(M.frame_of(quat, pat, cm, toggle, flag)[1], pat, cm)
        d.add('centre_follows_track', got[:2], cm)
        d.add('gates_follow_track', got[2:], (native.rng, native.spd), max(1.0, abs(native.rng)))
        # coast one step later
        t2 = f32(t + 1.0 / 48)
        pose2 = (np.float32(pos + vel / 48).astype(float), quat, pose[2])
        e.wf(f, t, t2)
        e.wf(f + 0x7c, *pose2[0], *quat, *pose2[2], 0.0, t2)
        rig.run(0x17)
        n2 = rig.read_tracks()[0]
        m2 = native.copy()
        fq2 = M.frame_of(quat, pat, cm, toggle, flag)[0]
        M.coast(m2, t2, pose2[0], tuple(f32(x) for x in fq2), pose2[2])
        record_diff(d, n2, m2, prefix='next_step_')
    out = dict(d.worst)
    out.update(counts)
    return out


def write_match_action(e, a, params, dir_f, dist_f, dop_f):
    e.wu(a + 4, params.limit)
    e.wb(a + 8, int(params.only_existing), 0)
    e.wf(a + 0xc, *params.time_limits)
    ti0, ti1 = params.pos_gate_time_initial
    e.wf(a + 0x14, ti0, 1.0 / ti0, 1.0 / (ti1 - ti0), params.pos_gate_range_initial, 1.0 / params.pos_gate_max_time,
         *params.pos_gate_range, 1.0 / params.doppler_gate_max_time, *params.doppler_gate_range)
    e.wb(a + 0x3c, 0)
    e.wf(a + 0x40, *dir_f)
    e.wf(a + 0x68, *dist_f)
    e.wf(a + 0x90, *dop_f)
    e.wu(a + 0xb8, 0xffffffff)


def rand_match_params(rng):
    return M.MatchParams(limit=32, only_existing=bool(rng.integers(0, 5) == 0),
                         time_limits=(f32(rng.uniform(0.001, 1.0)), f32(rng.choice([2.0, 6.0, M.HUGE]))),
                         pos_gate_time_initial=(f32(rng.uniform(1, 3)), f32(rng.uniform(3.5, 6))),
                         pos_gate_range_initial=f32(rng.choice([0.0, 800.0, 1800.0])),
                         pos_gate_max_time=f32(rng.uniform(1, 3)),
                         pos_gate_range=(0.0, f32(rng.uniform(200, 1500))),
                         doppler_gate_max_time=f32(rng.uniform(1, 3)),
                         doppler_gate_range=(0.0, f32(rng.uniform(50, 500))))


def check_tws_batch(e, rng, n):
    """action 0x19 (gate matching of a whole candidate list) through the interpreter"""
    d = Diff()
    counts = {'cases': 0, 'candidates': 0, 'matched': 0, 'new_track': 0, 'choice_differs': 0}
    e.wb(0x147b26270, 1)
    e.wf(0x14805fec0, 9.0)
    e.wb(0x14805fee0, 1)
    e.wb(0x14805fee1, 1)
    for case in range(n):
        rig = Rig(e)
        normalize = int(rng.integers(0, 2))
        e.wb(0x14805fec4, normalize)
        pat = rand_pattern(rng, kind=1)
        pat.yaw_stab = 0.0
        put_pattern(e, rig.patterns, pat)
        e.wu(rig.radar + 0x54, 0)
        centre = (f32(rng.uniform(-0.3, 0.3)), f32(rng.uniform(-0.2, 0.2)))
        e.wf(rig.radar + 0x553c, *centre)
        t = f32(rng.uniform(100, 400))
        pos, _, vel = rand_pose(rng)
        quat = tuple(f32(x) for x in M.euler_quat(float(rng.uniform(-3, 3)), float(rng.uniform(-0.5, 0.5)), float(rng.uniform(-1, 1))))
        fq = tuple(f32(x) for x in M.frame_of(quat, pat, centre, 0, 0)[0])
        now = (np.float32(pos).astype(float), fq, np.float32(vel).astype(float))
        recs = []
        for i in range(int(rng.integers(0, 6))):
            r = M.Record()
            age = float(rng.uniform(0.02, 3.0))
            r.pos, r.quat, r.vel = pos - vel * age, fq, vel.copy()
            target = pos + M.qrot(fq, np.array([rng.uniform(3000, 40000), rng.uniform(-3000, 3000), rng.uniform(-8000, 8000)]))
            M.set_from_world(r, target, rng.uniform(-300, 300, 3), float(rng.uniform(-300, 300)), float(rng.uniform(-10, 10)))
            r.time, r.coasted, r.ident = t - age, float(rng.choice([0.0, 0.0, age * 0.5])), 100 + i
            r.start = r.time - float(rng.uniform(0, 6))
            recs.append(get_record_copy(r))
        rig.tracks(recs)
        cands = []
        for i in range(int(rng.integers(0, 6))):
            ct = f32(t - float(rng.uniform(0.0, 1.5)))
            cpose = (np.float32(pos - vel * (t - ct)).astype(float), fq, now[2])
            if recs and rng.integers(0, 4):
                src = recs[int(rng.integers(0, len(recs)))]
                tp, tv, ts, trate = M.state_of(src)
                dt = ct - src.time
                # never exactly on the prediction: an exact tie is decided by single-precision rounding
                tp = tp + tv * dt + rng.normal(size=3) * float(rng.choice([5.0, 20.0, 200.0, 1500.0]))
                ts = ts + trate * dt + float(rng.normal()) * float(rng.choice([2.0, 5.0, 60.0, 400.0]))
            else:
                tp = cpose[0] + M.qrot(fq, np.array([rng.uniform(3000, 40000), rng.uniform(-3000, 3000), rng.uniform(-8000, 8000)]))
                ts = float(rng.uniform(-300, 300))
            h = M.Record()
            h.pos, h.quat, h.vel = cpose
            M.set_from_world(h, tp, np.zeros(3), ts, 0.0)
            cands.append(M.Measurement(head=0.5, az=f32(h.az), el=f32(h.el), w0=f32(0.01), w1=f32(0.02), rng=f32(h.rng), spd=f32(h.spd),
                                       ident=200 + i, time=ct, cls=1, err=np.zeros(3), pos=cpose[0], quat=cpose[1], vel=cpose[2]))
        for i, c in enumerate(cands):
            a = rig.radar + 0x6744 + 0x70 * i
            e.wf(a, c.head, c.az, c.el, c.w0, c.w1, c.rng, c.spd)
            e.wu(a + 0x28, c.ident)
            e.wf(a + 0x2c, c.time)
            e.wb(a + 0x30, c.cls)
            e.wu(a + 0x34, 3)
            e.wf(a + 0x38, *c.pos, *c.quat, *c.vel)
            e.wf(a + 0x60, 0.0, 0.0, 0.0)
            e.wu(a + 0x6c, 0)
        e.wu(rig.radar + 0x6740, len(cands))
        params = rand_match_params(rng)
        dir_f, dist_f, dop_f = ([f32(x) for x in rand_filter(rng, s)] for s in (0.05, 300.0, 60.0))
        write_match_action(e, rig.action, params, dir_f, dist_f, dop_f)
        f = rig.frame
        e.wf(f, t - 1.0 / 48, t)
        e.wf(f + 0x7c, *now[0], *quat, *now[2], 0.0, t)
        e.wu(f + 0xb4, 0)
        rig.run(0x19)
        native = rig.read_tracks()
        model = [r.copy() for r in recs]
        owner = M.match_candidates(model, cands, params, 9.0, f32(pat.period) if normalize else None)
        for ci, c in enumerate(cands):
            ti = owner[ci]
            if ti < 0:
                if params.only_existing:
                    continue
                model.append(M.Record())
                ti = len(model) - 1
                counts['new_track'] += 1
            else:
                counts['matched'] += 1
            if not M.update(model[ti], c, now, dir_f, dist_f, dop_f):
                M.coast_in(model[ti], t, c.pos, c.quat, c.vel)
        counts['cases'] += 1
        counts['candidates'] += len(cands)
        if [r.ident for r in native] != [r.ident for r in model] or e.ru(rig.radar + 0x6740) != 0:
            counts['choice_differs'] += 1
            continue
        for nr, mr in zip(native, model):
            record_diff(d, nr, mr)
    out = dict(d.worst)
    out.update(counts)
    return out


def check_noise(e, rng, n):
    """measurement error of action 2: instructions 1436b9b08..1436b9cc8 with the engine's noise tables"""
    from unicorn import x86_const as X
    d = Diff()
    tables = M.noise_tables()
    e.wu(0x148053f60, *tables[0])
    e.wf(0x148054770, *tables[1])
    speed, gain = f32(0.15), f32(7.5)
    e.wf(0x14805fdc0, speed, gain)
    stack = 0x7ffd00000000 + 0x200000
    xf = lambda reg: struct.unpack('<f', struct.pack('<I', e.m.reg_read(reg) & 0xffffffff))[0]
    for case in range(n):
        e.reset_heap()
        sig, frame = e.alloc(0x9c), e.alloc(0x140)
        ang, dist = f32(rng.choice([0.0, 0.05, 0.1]) * 0.0174532924), f32(rng.choice([0.0, 10.0, 15.0, 150.0]))
        e.wf(sig + 0x10, ang, dist)
        t = f32(rng.uniform(0, 3000))
        e.wf(frame + 0x6c, t)
        seeds = [f32(rng.uniform(-20, 20)) for _ in range(3)]
        e.wf(stack + 0x5e0, *seeds)
        e.wq(stack + 0x90, frame)
        m = e.m
        m.reg_write(X.UC_X86_REG_RSP, stack)
        m.reg_write(X.UC_X86_REG_RBP, sig)
        m.reg_write(X.UC_X86_REG_MXCSR, 0x1f80)
        e.touch(0x1436b9b08, 0x200)
        m.emu_start(0x1436b9b08, 0x1436b9cc8, count=100000)
        el, rng_err = xf(X.UC_X86_REG_XMM14), xf(X.UC_X86_REG_XMM10)
        left, right, frac = xf(X.UC_X86_REG_XMM8), xf(X.UC_X86_REG_XMM12), xf(X.UC_X86_REG_XMM15)
        az = ((right - left) * ((3.0 - 2.0 * frac) * frac * frac) + left) * xf(X.UC_X86_REG_XMM6)
        m_az, m_el, m_rng = M.measurement_errors(seeds, t, ang, dist, speed, gain, tables)
        # the game forms (seed * 60 + t) * speed in single precision; a model in double differs
        # by the rounding of that argument times the slope of the noise
        d.add('azimuth_error', az, m_az, max(ang * gain, 1e-9))
        d.add('elevation_error', el, m_el, max(ang * gain, 1e-9))
        d.add('range_error', rng_err, m_rng, max(dist * gain, 1e-9))
    return d.worst


CHECKS = {'frame': check_frame, 'noise': check_noise, 'tws_batch': check_tws_batch, 'track': check_track, 'events': check_events, 'illumination': check_illumination, 'clear': check_clear, 'brightness': check_brightness,
          'steps': check_steps, 'priority': check_priority, 'tws': check_tws, 'phase': check_phase, 'clamp': check_clamp, 'beam': check_beam, 'point': check_point, 'state': check_state, 'set': check_set, 'coast': check_coast, 'filter': check_filter}


COUNTERS = ('accepted', 'rejected', 'started', 'matched', 'new_track', 'no_track', 'coasted_tracks', 'cases', 'steps', 'on_steps',
            'with_event', 'tracks_removed', 'detected', 'steps_max', 'backlog_dropped', 'evicted', 'logger_state', 'tracks_left',
            'queue_left', 'dispatch_got', 'candidates')
MUST_BE_ONE = ('dispatch_rules', 'init_reaches_inactive', 'raised_event_handled_first')
# Largest difference accepted between the double-precision model and the game's single
# precision. Rates are differences of positions tens of kilometres from the origin
# divided by a 1/48 s step, so their rounding noise is the largest.
LOOSE = {'range_rate': 0.5, 'velocity': 0.05, 'speed': 0.01, 'speed_rate': 0.01, 'pose': 2e-3,
         'az': 1e-4, 'el': 1e-4, 'az_rate': 1e-4, 'el_rate': 1e-4, 'range_rel': 1e-4,
         'azimuth_error': 2e-3, 'elevation_error': 2e-3, 'range_error': 2e-3}


def verdict(result):
    bad = []
    for key, v in result.items():
        if key in COUNTERS:
            continue
        if key in MUST_BE_ONE:
            if v != 1:
                bad.append(key)
        elif 'differs' in key:
            if v != 0:
                bad.append(key)
        else:
            base = key.replace('next_step_', '')
            if v > LOOSE.get(base, 2e-5):
                bad.append(key)
    return bad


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
    result, failed = {}, {}
    for name in names or list(CHECKS):
        rng = np.random.default_rng(seed)
        result[name] = CHECKS[name](e, rng, n)
        bad = verdict(result[name])
        if bad:
            failed[name] = bad
        shown = {k: (float('%.3g' % v) if isinstance(v, (int, float)) else v) for k, v in result[name].items()}
        print('%-4s %s: %s %s' % ('FAIL' if bad else 'ok', name, CHECKS[name].__doc__, shown))
    print('checks %d, failed %d %s' % (len(result), len(failed), failed if failed else ''))
    if out:
        from rex import BINARY_SHA256
        Path(out).parent.mkdir(parents=True, exist_ok=True)
        Path(out).write_text(json.dumps({
            'task': 'launcher radar recovery: reading against the original routines under emulation',
            'status': 'final', 'command': 'launcher_radar_check.py ' + ' '.join(args),
            'executable_sha256': BINARY_SHA256, 'build': '2.61.0.69', 'cases_per_check': n, 'seed': seed,
            'failed': failed, 'largest_difference': result}, indent=1, default=float))
    return 1 if failed else 0


if __name__ == '__main__':
    raise SystemExit(main())
