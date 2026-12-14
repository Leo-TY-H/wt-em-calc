"""Reference model of the launcher radar's track arithmetic (research).

A reading of the game routines, written out in double precision so that
`launcher_radar_check.py` can compare it with the original instructions run
under emulation. It is not a port: the game computes in single precision with
its own polynomial sine/cosine, so agreement is to rounding, not bit for bit.

Frame convention found in the routines: x forward, y up, z right; a direction
with azimuth `az` and elevation `el` is (cos el cos az, sin el, -cos el sin az).
Quaternions are (x, y, z, w).
"""
import math

import numpy as np

HUGE = 2147440000.0          # 1472a92b4: a limit that is not active
GAIN_STEPS_MAX = 10.0        # 1472ab004


def qrot(q, v):
    x, y, z, w = q
    u = np.array([x, y, z], float)
    v = np.asarray(v, float)
    return v + 2.0 * np.cross(u, np.cross(u, v) + w * v)


def qrot_inv(q, v):
    x, y, z, w = q
    return qrot((-x, -y, -z, w), v)


def los_axes(az, el):
    """Columns: along the line of sight, 'up' across it, 'right' across it."""
    ca, sa, ce, se = math.cos(az), math.sin(az), math.cos(el), math.sin(el)
    fwd = np.array([ce * ca, se, -ce * sa])
    up = np.array([-se * ca, ce, se * sa])
    right = np.array([sa, 0.0, ca])
    return fwd, up, right


class Record:
    """The fields of a 0x8c-byte track record that the arithmetic uses."""
    __slots__ = ('az', 'el', 'w0', 'w1', 'rng', 'spd', 'ident', 'time', 'pos', 'quat', 'vel', 'start', 'coasted',
                 'rejected', 'err', 'az_rate', 'el_rate', 'rng_rate', 'spd_rate', 'head', 'cls')

    def __init__(self):
        self.az = self.el = self.w0 = self.w1 = self.rng = self.spd = 0.0
        self.ident = -1
        self.time = 0.0
        self.pos = np.zeros(3)
        self.quat = (0.0, 0.0, 0.0, 1.0)
        self.vel = np.zeros(3)
        self.start = HUGE
        self.coasted = 0.0
        self.rejected = 0
        self.err = np.zeros(3)
        self.az_rate = self.el_rate = self.rng_rate = self.spd_rate = 0.0
        self.head = 0.0
        self.cls = 0

    def copy(self):
        r = Record()
        for k in self.__slots__:
            v = getattr(self, k)
            setattr(r, k, v.copy() if isinstance(v, np.ndarray) else v)
        return r


def point_of(pos, quat, vel, az, el, rng, spd):
    """1436af3c0: world point of a measurement and the target's own radial speed."""
    fwd, _, _ = los_axes(az, el)
    d = qrot(quat, fwd)
    return np.asarray(pos, float) + rng * d, spd - float(np.dot(d, vel))


def state_of(rec):
    """1436bff30: world position, world velocity, target radial speed, its rate."""
    fwd, up, right = los_axes(rec.az, rec.el)
    d = qrot(rec.quat, fwd)
    pos = rec.pos + rec.rng * d
    local = rec.rng_rate * fwd + (rec.rng * rec.el_rate) * up + (-rec.rng * rec.az_rate) * right
    vel = rec.vel + qrot(rec.quat, local)
    return pos, vel, rec.spd - float(np.dot(d, rec.vel)), rec.spd_rate


def set_from_world(rec, pos, vel, spd, rate):
    """1436afa70: write angles, range, rates and speed from a world state, in the record's pose."""
    rel = qrot_inv(rec.quat, np.asarray(pos, float) - rec.pos)
    rng = float(np.linalg.norm(rel))
    rec.az = -math.atan2(rel[2], rel[0])
    rec.el = math.atan2(rel[1], math.hypot(rel[0], rel[2]))
    rec.rng = rng
    fwd, up, right = los_axes(rec.az, rec.el)
    d = qrot(rec.quat, fwd)
    rec.spd = spd + float(np.dot(d, rec.vel))
    v = qrot_inv(rec.quat, np.asarray(vel, float) - rec.vel)
    inv = 1.0 / rng if abs(rng) > 4e-19 else 0.0
    rec.az_rate = -float(np.dot(v, right)) * inv
    rec.el_rate = float(np.dot(v, up)) * inv
    rec.rng_rate = float(np.dot(v, fwd))
    rec.spd_rate = rate


def coast(rec, t, pos, quat, vel):
    """1436bfe50: carry a record to time t in the pose (pos, quat, vel) of that time."""
    p, v, s, r = state_of(rec)
    dt = t - rec.time
    p = p + v * dt
    rec.coasted += dt
    rec.time = t
    rec.pos = np.asarray(pos, float).copy()
    rec.quat = tuple(quat)
    rec.vel = np.asarray(vel, float).copy()
    set_from_world(rec, p, v, r * dt + s, r)


class Measurement:
    """What a detection hands to the filter (the head of a detection record)."""
    __slots__ = ('head', 'az', 'el', 'w0', 'w1', 'rng', 'spd', 'ident', 'time', 'cls', 'err', 'pos', 'quat', 'vel')

    def __init__(self, **kw):
        self.head = self.az = self.el = self.w0 = self.w1 = self.rng = self.spd = 0.0
        self.ident, self.time, self.cls = -1, 0.0, 0
        self.err = np.zeros(3)
        self.pos, self.quat, self.vel = np.zeros(3), (0.0, 0.0, 0.0, 1.0), np.zeros(3)
        for k, v in kw.items():
            setattr(self, k, v)


def set_rates(rec, vel, rate):
    """1436d2350: rates of a record from a world velocity."""
    fwd, up, right = los_axes(rec.az, rec.el)
    v = qrot_inv(rec.quat, np.asarray(vel, float) - rec.vel)
    inv = 1.0 / rec.rng if abs(rec.rng) > 4e-19 else 0.0
    rec.az_rate = -float(np.dot(v, right)) * inv
    rec.el_rate = float(np.dot(v, up)) * inv
    rec.rng_rate = float(np.dot(v, fwd))
    rec.spd_rate = rate


def gains(f, dt):
    """alpha and betta of a filter block for an interval dt (f = the 10 floats of 143695cb0)."""
    n = min(f[2] * dt, GAIN_STEPS_MAX)
    if n > 0.0:
        return 1.0 - (1.0 - f[0]) ** n, 1.0 - (1.0 - f[1]) ** (n * n)
    return 1.0, 1.0


def limits(f, age, k):
    """(change limit, rate limit) of a filter block; a limit not yet active is HUGE."""
    change = (f[8] - f[7]) * k + f[7] if f[6] < age else HUGE
    rate = (f[5] - f[4]) * k + f[4] if f[3] < age else HUGE
    return change, rate


def update(rec, m, now_pose, dir_f, dist_f, dop_f, compensate=True, interpolate=True):
    """1436beb60: correct a track record with a measurement. Returns True when accepted.

    now_pose = (pos, quat, vel) of the radar at the time of the call; the measurement
    carries the pose at which it was taken.
    """
    if m.time <= rec.start:
        rec.head, rec.az, rec.el, rec.w0, rec.w1, rec.rng, rec.spd = m.head, m.az, m.el, m.w0, m.w1, m.rng, m.spd
        rec.err = np.asarray(m.err, float).copy()
        rec.start = m.time
        rec.pos, rec.quat, rec.vel = np.asarray(m.pos, float).copy(), tuple(m.quat), np.asarray(m.vel, float).copy()
        point, _ = point_of(m.pos, m.quat, m.vel, m.az, m.el, m.rng, m.spd)
        d = point - rec.pos
        n = float(np.linalg.norm(d))
        d = d / n if n > 4e-19 else d * 0.0
        set_rates(rec, d * (float(np.dot(rec.vel, d)) - m.spd), 0.0)
        rec.coasted, rec.ident, rec.cls, rec.time = 0.0, m.ident, m.cls, m.time
        return True

    m_az, m_el, m_rng = m.az, m.el, m.rng
    if compensate:
        rec.az -= rec.err[0]
        rec.el -= rec.err[1]
        rec.rng -= rec.err[2]
        m_az -= m.err[0]
        m_el -= m.err[1]
        m_rng -= m.err[2]
    saved = (rec.az, rec.el, rec.rng)

    fwd, up, right = los_axes(rec.az, rec.el)
    d = qrot(rec.quat, fwd)
    local = rec.rng_rate * fwd + (rec.rng * rec.el_rate) * up + (-rec.rng * rec.az_rate) * right
    v = rec.vel + qrot(rec.quat, local)            # target velocity, world
    vr = float(np.dot(d, v))                        # along the line of sight
    vt = v - vr * d                                 # across it
    s = rec.spd - float(np.dot(rec.vel, d))         # target radial speed
    rate = rec.spd_rate
    pm, sm = point_of(m.pos, m.quat, m.vel, m_az, m_el, m_rng, m.spd)

    dt = m.time - rec.time
    if rec.rejected == 1 and not interpolate:
        t0 = np.zeros(3)
        r0 = rec.rng
    else:
        c = rec.coasted
        dt += c
        r0 = rec.rng - c * vr
        t0 = -vt * c
        s -= c * rate
    inv = 1.0 / dt if abs(dt) > 4e-19 else 0.0
    age = m.time - rec.start
    ok = False

    # radial speed
    a_s, b_s = gains(dop_f, dt)
    lim_c, lim_r = limits(dop_f, age, min(1.0, dop_f[9] * rec.coasted))
    s_pred = dt * rate + s
    innov_s = sm - s_pred
    d_rate = b_s * inv * innov_s
    if abs(d_rate) < lim_c * dt and abs(d_rate + rate) < lim_r:
        # range
        a_r, b_r = gains(dist_f, dt)
        lim_c, lim_r = limits(dist_f, age, min(1.0, dist_f[9] * rec.coasted))
        mv = pm - rec.pos
        mr = float(np.dot(mv, d))
        r_pred = dt * vr + r0
        innov_r = mr - r_pred
        d_vr = b_r * inv * innov_r
        if abs(d_vr) < lim_c * dt and abs(d_vr + vr) < lim_r:
            vr_new = d_vr + vr
            # direction
            a_d, b_d = gains(dir_f, dt)
            r_new = a_r * innov_r + r_pred
            lim_c, lim_r = limits(dir_f, age, min(1.0, dir_f[9] * rec.coasted))
            if lim_c != HUGE:
                lim_c *= r_new
            if lim_r != HUGE:
                lim_r *= r_new
            t_pred = dt * vt + t0
            e = mv - (d * mr + t_pred)
            d_vt = b_d * inv * e
            if float(np.dot(d_vt, d_vt)) < (lim_c * dt) ** 2:
                vt_new = d_vt + vt
                if float(np.dot(vt_new, vt_new)) < lim_r ** 2:
                    pos_new = rec.pos + t_pred + r_new * d + a_d * e
                    vel_new = vt_new + d * vr_new
                    rec.rejected = 0
                    rec.pos, rec.quat, rec.vel = np.asarray(now_pose[0], float).copy(), tuple(now_pose[1]), np.asarray(now_pose[2], float).copy()
                    set_from_world(rec, pos_new, vel_new, a_s * innov_s + s_pred, d_rate + rate)
                    rec.w0, rec.w1 = m.w0, m.w1
                    rec.err = np.asarray(m.err, float).copy()
                    if compensate:
                        rec.az += rec.err[0]
                        rec.el += rec.err[1]
                        rec.rng += rec.err[2]
                    rec.coasted, rec.ident, rec.cls, rec.time, rec.head = 0.0, m.ident, m.cls, m.time, m.head
                    ok = True
    if not ok:
        rec.rejected = 1
        if compensate:
            rec.az, rec.el, rec.rng = saved[0] + rec.err[0], saved[1] + rec.err[1], saved[2] + rec.err[2]
    return ok


# ---- antenna frame and scan patterns ---------------------------------------

def qmul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz)


def qaxis(axis, angle):
    s, c = math.sin(angle / 2), math.cos(angle / 2)
    return (axis[0] * s, axis[1] * s, axis[2] * s, c)


def euler_quat(heading, pitch, roll):
    """Heading about y, then pitch about z, then roll about x (the forward axis)."""
    return qmul(qmul(qaxis((0, 1, 0), heading), qaxis((0, 0, 1), pitch)), qaxis((1, 0, 0), roll))


def quat_euler(q):
    n = math.sqrt(sum(c * c for c in q))
    q = tuple(c / n for c in q)
    f, up = qrot(q, (1, 0, 0)), qrot(q, (0, 1, 0))
    heading = math.atan2(-f[2], f[0])
    pitch = math.asin(max(-1.0, min(1.0, f[1])))
    ul = qrot_inv(euler_quat(heading, pitch, 0.0), up)
    return heading, pitch, math.atan2(ul[2], ul[1])


class Pattern:
    """A scan pattern record (0x68 bytes); angles in radians, stabilisation limits in degrees."""

    def __init__(self, **kw):
        self.type = 0                       # 0 none, 1 pyramide, 2 cylinder, 3 cone, 4 target
        self.az_min, self.el_min, self.az_max, self.el_max = -1.2, -1.0, 1.2, 1.0
        self.yaw_stab = self.pitch_stab = self.roll_stab = 0.0
        self.pitch_mandatory = False
        self.width = self.bar_height = 0.0
        self.bars = 1
        self.row_major = True
        self.bars_one_way = True
        self.smooth_major = False
        self.center_elevation = 0.0
        self.period = 1.0
        self.phase_shift = [0.0]
        for k, v in kw.items():
            setattr(self, k, v)

    def half_extents(self):
        """(azimuth, elevation) half extent of the scanned zone."""
        if self.type == 3:
            return self.width, self.width
        if self.type == 2:
            bars = self.bar_height * 0.5 * self.bars
            return (math.pi, bars) if self.row_major else (bars, math.pi)
        if self.type == 1:
            bars = self.bar_height * 0.5 * self.bars
            return (self.width, bars) if self.row_major else (bars, self.width)
        return 0.0, 0.0


STAB_MIN = 0.01             # 146ca04e4: a stabilisation limit at or below this is off
STAB_PITCH_ZONE_MAX = 1.5607964   # 14733afe8
STAB_YAW_ZONE_MAX = 3.1315928     # 14733afec


def clamp(v, lo, hi):
    return min(max(v, lo), hi)


def frame_of(quat, pat, centre, toggle, flag):
    """1436a7110 (turret angle 0): scan frame and the (yaw, pitch) taken out by stabilisation.

    The frame keeps the owner's heading, pitch and roll except for the part each
    stabilisation limit can absorb. `toggle` is radar byte +0x5544, `flag` the owner
    byte from 14067b8d0.
    """
    heading, pitch, roll = quat_euler(quat)
    az_half, el_half = pat.half_extents()
    out_pitch = 0.0
    if (toggle or pat.pitch_mandatory) and pat.pitch_stab > STAB_MIN:
        c = math.degrees(centre[1])
        out_pitch = clamp(math.degrees(pitch), c - pat.pitch_stab, c + pat.pitch_stab)
        if flag and math.radians(pat.pitch_stab) + el_half < STAB_PITCH_ZONE_MAX:
            lo = (pat.el_min + el_half) - (pat.center_elevation + centre[1])
            hi = pat.el_max - (el_half + pat.center_elevation + centre[1])
            if lo < hi:
                out_pitch = -clamp(-out_pitch, math.degrees(lo), math.degrees(hi))
    out_roll = clamp(math.degrees(roll), -pat.roll_stab, pat.roll_stab) if pat.roll_stab > 0.0 else 0.0
    frame = euler_quat(heading, pitch - math.radians(out_pitch), roll - math.radians(out_roll))
    out_yaw = 0.0
    if pat.yaw_stab > STAB_MIN:
        # heading of the frame as it stands after the pitch and roll parts (it differs from the
        # owner's heading only when the pitch part carries the frame over the vertical)
        out_yaw = clamp(math.degrees(quat_euler(frame)[0]), -pat.yaw_stab, pat.yaw_stab)
        if flag and math.radians(pat.yaw_stab) + az_half < STAB_YAW_ZONE_MAX:
            lo = (pat.az_min + az_half) - centre[0]
            hi = pat.az_max - (az_half + centre[0])
            if lo < hi:
                out_yaw = clamp(out_yaw, math.degrees(lo), math.degrees(hi))
        # the yaw is taken out about the frame's own vertical axis
        frame = qmul(frame, qaxis((0, 1, 0), -math.radians(out_yaw)))
    return frame, (math.radians(out_yaw), math.radians(out_pitch))


def wrap(a):
    """Into (-pi, pi], as the game does it (fmod, then one correction)."""
    v = math.fmod(a, 2 * math.pi)
    if v > math.pi:
        return v - 2 * math.pi
    if v < -math.pi:
        return v + 2 * math.pi
    return v


def clamp_centre(off, pat, centre):
    """1436af190: keep the whole scanned zone inside the gimbal limits.

    `off` = the (yaw, pitch) that frame_of took out; limits are in the airframe.
    """
    az_half, el_half = pat.half_extents()
    a = wrap(centre[0] - off[0])
    a = min(max(az_half + pat.az_min, a), pat.az_max - az_half)
    lo = (el_half - pat.center_elevation) + pat.el_min
    hi = pat.el_max - (el_half + pat.center_elevation)
    b = wrap(centre[1] - off[1])
    b = min(max(lo, b), hi)
    return wrap(a + off[0]), wrap(b + off[1])


def clamp_direction(off, pat, direction):
    """1436a79e0: keep one beam direction inside the gimbal limits."""
    a = min(max(pat.az_min, wrap(direction[0] - off[0])), pat.az_max)
    b = min(max(pat.el_min, wrap(direction[1] - off[1])), pat.el_max)
    return wrap(a + off[0]), wrap(b + off[1])


def _raster(pat, phase, frame):
    """Pyramide: (along, across) of the beam relative to the zone centre."""
    n = pat.bars
    x = phase * n
    k = min(max(int(math.floor(x)), 0), n - 1)
    f = x - k
    if k & 1:
        f = 1.0 - f
    if n & frame & 1:
        f = 1.0 - f
    c = x if (pat.smooth_major and n > 1) else float(k)
    if not pat.bars_one_way and frame & 1:
        c = (n - 1.0) - c
    return (2.0 * f - 1.0) * pat.width, ((n * 0.5 - 0.5) - c) * pat.bar_height, k


def beam_direction(pat, centre, phase, frame):
    """1436a5e90: beam azimuth and elevation at a phase (0..1) of frame number `frame`."""
    el0 = centre[1] + pat.center_elevation
    if pat.type == 0:
        return centre[0], el0
    if pat.type == 1:
        along, across, _ = _raster(pat, phase, frame)
        if pat.row_major:
            return wrap(centre[0] + along), wrap(el0 + across)
        return wrap(centre[0] + across), wrap(el0 + along)
    if pat.type == 3:
        a, radius = 2 * math.pi * phase, math.sin(pat.width)   # the circle's radius is sin(width), in radians
        return wrap(centre[0] - radius * math.cos(a)), wrap(el0 - radius * math.sin(a))
    raise NotImplementedError('pattern type %d' % pat.type)


BOX_FLOOR = -3.1414928       # 14733afe4


def beam_box(pat, centre, phase_a, frame_a, phase_b, frame_b):
    """1436a6370: (az min, el min, az max, el max) swept from phase_a to phase_b."""
    if phase_a < 0 or phase_a > 1 or phase_b < 0 or phase_b > 1 or ((frame_b - frame_a) & 0xffffffff) > 1 or phase_b < phase_a:
        return (0.0, 0.0, 0.0, 0.0)
    el0 = centre[1] + pat.center_elevation
    if pat.type == 0:
        return (centre[0], el0, centre[0], el0)
    if pat.type == 3:
        # bounding box of the arc of the circle between the two phases
        radius = math.sin(pat.width)
        pts = [(-radius * math.cos(2 * math.pi * ph), -radius * math.sin(2 * math.pi * ph)) for ph in (phase_a, phase_b)]
        pts += [(-radius * math.cos(2 * math.pi * q), -radius * math.sin(2 * math.pi * q))
                for q in (0.0, 0.25, 0.5, 0.75, 1.0) if phase_a <= q <= phase_b]
        return (wrap(centre[0] + min(x for x, _ in pts)), wrap(el0 + min(y for _, y in pts)),
                wrap(centre[0] + max(x for x, _ in pts)), wrap(el0 + max(y for _, y in pts)))
    if pat.type != 1:
        raise NotImplementedError('pattern type %d' % pat.type)
    w = pat.width
    al_a, ac_a, k_a = _raster(pat, phase_a, frame_a)
    al_b, ac_b, k_b = _raster(pat, phase_b, frame_b)
    lo, hi = -w, w
    gap = abs(k_a - k_b)
    if gap == 0:
        lo, hi = min(al_a, al_b), max(al_a, al_b)
    elif gap == 1:
        if k_a & 1:
            hi = max(al_a, al_b)
        else:
            lo = min(al_a, al_b)
    lo = max(lo, BOX_FLOOR)
    c_lo, c_hi = max(min(ac_a, ac_b), BOX_FLOOR), max(ac_a, ac_b)
    if pat.row_major:
        return (wrap(lo + centre[0]), wrap(c_lo + el0), wrap(centre[0] + hi), wrap(el0 + c_hi))
    return (wrap(c_lo + centre[0]), wrap(lo + el0), wrap(centre[0] + c_hi), wrap(el0 + hi))


def raster_phase(pat, centre, direction, frame):
    """1436aab40: the phase (0..1) of the frame at which the beam passes a direction.

    A direction off the raster is taken to the nearest bar and to the nearest point of
    that bar; the caller clamps the result to 0..1.
    """
    el0 = centre[1] + pat.center_elevation
    d_az, d_el = wrap(direction[0] - centre[0]), wrap(direction[1] - el0)
    if pat.type == 3:
        return (math.atan2(d_el, d_az) + math.pi) / (2 * math.pi)
    if pat.type != 1:
        raise NotImplementedError('pattern type %d' % pat.type)
    n = pat.bars
    along, across = (d_az, d_el) if pat.row_major else (d_el, d_az)
    c = ((0.5 * n - 0.5) * pat.bar_height - across) / pat.bar_height if abs(pat.bar_height) > 4e-19 else 0.0
    c = max(c, 0.0)
    if n == 1 or not pat.smooth_major:
        k = math.floor(c + 0.5)
        if not pat.bars_one_way and frame & 1:
            k = (n - 1) - k
    else:
        if not pat.bars_one_way and frame & 1:
            c = (n - 1.0) - c
        k = math.floor(c)
    k = min(max(k, 0), n - 1)
    f = min(max((along / pat.width + 1.0) * 0.5, 0.0), 1.0) if abs(pat.width) > 4e-19 else 0.0
    if k & 1:
        f = 1.0 - f
    if n & frame & 1:
        f = 1.0 - f
    return (k + f) / n


# ---- track-while-scan association (action 0x16, gate matching) ------------------

MATCH_TIME_BIAS = 0.001      # 1472a91f0


class MatchParams:
    """Parameters of actions 0x16 / 0x19 as the parser 1436cfd60 stores them."""

    def __init__(self, **kw):
        self.limit = 10
        self.only_existing = False
        self.time_limits = (0.001, HUGE)
        self.pos_gate_time_initial = (2.0, 4.0)
        self.pos_gate_range_initial = 0.0
        self.pos_gate_max_time = 2.0
        self.pos_gate_range = (0.0, 1000.0)
        self.doppler_gate_max_time = 2.0
        self.doppler_gate_range = (0.0, 400.0)
        for k, v in kw.items():
            setattr(self, k, v)


class _Gates:
    """The matching gates of actions 0x16 / 0x19, rescaled to the scan period when asked."""

    def __init__(self, params, period=None):
        self.t_init = params.pos_gate_time_initial[0]
        self.inv_init = 1.0 / self.t_init if abs(self.t_init) > 4e-19 else 0.0
        ramp = params.pos_gate_time_initial[1] - self.t_init
        self.inv_ramp = 1.0 / ramp if abs(ramp) > 4e-19 else 0.0
        self.r_init = params.pos_gate_range_initial
        self.inv_pos = 1.0 / params.pos_gate_max_time if abs(params.pos_gate_max_time) > 4e-19 else 0.0
        self.g0, self.g1 = params.pos_gate_range
        self.inv_dop = 1.0 / params.doppler_gate_max_time if abs(params.doppler_gate_max_time) > 4e-19 else 0.0
        self.d0, self.d1 = params.doppler_gate_range
        if period is not None:
            p = min(max(params.time_limits[0], period), params.time_limits[1])
            k = p / self.t_init
            self.inv_init *= 1.0 / k
            self.inv_ramp *= 1.0 / k
            self.r_init *= k
            q = (self.inv_pos * p) ** 2
            self.g0, self.g1 = self.g0 * q, self.g1 * q
            self.d0, self.d1 = self.d0 * self.inv_dop * p, self.d1 * self.inv_dop * p
            self.t_init = p
            self.inv_pos = self.inv_dop = 1.0 / p if abs(p) > 4e-19 else 0.0

    def position(self, age, since_start):
        gi = self.r_init
        if self.t_init <= since_start:
            gi = (1.0 - min(1.0, (since_start - self.t_init) * self.inv_ramp)) * self.r_init
        gi = age * self.inv_init * gi
        x = min(max(age * self.inv_pos, 0.0), 1.0)
        return max(x * x * (self.g1 - self.g0) + self.g0, gi)

    def speed(self, age):
        y = min(max(age * self.inv_dop, 0.0), 1.0)
        return y * (self.d1 - self.d0) + self.d0


MATCH_FAR = 4.6114986e18     # 14733b040


def match_gates(tracks, point, speed, t, params, min_dist, period=None):
    """Action 0x16: index of the track a detection belongs to under gate matching, or -1.

    point, speed = world point and target radial speed of the detection (point_of);
    min_dist = targetMatchingMinDist squared, as the game stores it;
    period = scan period when normalizeTargetMatchingToScanPeriod applies, else None.
    """
    g = _Gates(params, period)
    best, index = MATCH_FAR, -1
    for i, rec in enumerate(tracks):
        age = (MATCH_TIME_BIAS + t - rec.time) + rec.coasted
        pos, _, s, _ = state_of(rec)
        gate = g.position(age, t - rec.start)
        d2 = float(np.dot(point - pos, point - pos))
        if d2 <= max(gate * gate, min_dist) and d2 <= best:
            if abs(s - speed) <= g.speed(age):
                best, index = d2, i
    return index


def match_candidates(tracks, cands, params, min_dist, period=None):
    """Action 0x19, gate matching: for each candidate the index of its track, or -1.

    Tracks are served in order; each takes the nearest candidate not yet taken that
    lies inside its gates. cands = Measurement list (each with its own pose and time).
    """
    g = _Gates(params, period)
    owner = [-1] * len(cands)
    for ti, rec in enumerate(tracks):
        pos, vel, s, rate = state_of(rec)
        best, pick = MATCH_FAR, -1
        for ci, c in enumerate(cands):
            if owner[ci] >= 0:
                continue
            point, speed = point_of(c.pos, c.quat, c.vel, c.az, c.el, c.rng, c.spd)
            dt = c.time - rec.time
            age = rec.coasted + MATCH_TIME_BIAS + dt
            gate = g.position(age, c.time - rec.start)
            diff = pos + vel * dt - point
            d2 = float(np.dot(diff, diff))
            if d2 <= max(gate * gate, min_dist) and abs((dt * rate + s) - speed) <= g.speed(age):
                if d2 < best:
                    pick = ci
                best = min(best, d2)
        if pick >= 0:
            owner[pick] = ti
    return owner


def coast_in(rec, t, pos, quat, vel):
    """Coasting used by action 0x19 after a rejected measurement (pose given by the caller)."""
    coast(rec, t, pos, quat, vel)


# ---- small state machines ---------------------------------------------------

class Illumination:
    """radar +0x5594 (flag), +0x5598 (transmitter index), +0x559c (time-out), +0x55a0 (last refresh)."""

    def __init__(self):
        self.flag, self.index, self.timeout, self.last = 0, -1, 0.0, 0.0

    def on(self):
        return self.index >= 0 or bool(self.flag)

    def set(self, cfg_index, flag, transmitter):
        """action 0x2e; cfg_index = the file's illuminationTransmitter index (config +0x1a8)."""
        if flag == 1 and cfg_index >= 0:
            self.flag, self.index = 0, cfg_index
        else:
            self.flag, self.index = flag, transmitter

    def set_timeout(self, t, time_out):
        """action 0x2f"""
        self.timeout, self.last = time_out + t, t

    def check(self, cfg_index, t, flag, transmitter, pause_max):
        """action 0x30"""
        if pause_max <= t - self.last or self.timeout <= t:
            self.flag, self.index = 0, -1
        else:
            self.set(cfg_index, flag, transmitter)
            self.last = t


def clear_tracks(tracks, active, selected, t, time_out, dir_rate_lim):
    """action 0x14. Returns (tracks, active index, selected id, cleanup event raised)."""
    had = len(tracks)
    tracks = list(tracks)
    if time_out >= 0.0:
        if not tracks:
            return tracks, active, selected, False
        i = 0
        while i < len(tracks):
            r = tracks[i]
            if time_out <= (t - r.time) + r.coasted or dir_rate_lim < abs(r.az_rate) or dir_rate_lim < abs(r.el_rate):
                del tracks[i]
                if active == i:
                    active = -1
                elif i < active:
                    active -= 1
            else:
                i += 1
        if active < 0:
            for j in range(len(tracks) - 1, -1, -1):
                if tracks[j].ident == selected:
                    active = j
                    break
            else:
                active, selected = -1, -1
    else:
        tracks, active = [], -1
    return tracks, active, selected, (not tracks and had >= 1)


def brightness(signal, clutter, interference, s_min, range_mult4, d0, d1):
    """Display test of action 2. Returns (b(S), 1.5 b(C), detected); dynamicRange = [d0, d1] in dB."""
    top = 2.0 ** (d0 * 0.332192808)
    e = d1 / d0 if abs(d0) > 4e-19 else 0.0
    den = 2.0 ** (d1 * 0.332192808) - 1.0
    g = 1.0 / den if abs(den) > 4e-19 else 0.0
    n = interference + s_min
    q = (1.0 / n if abs(n) > 4e-19 else 0.0) * range_mult4
    b_s = (min(signal * q + 1.0, top) ** e - 1.0) * g
    b_c = g * 1.5 * (min(clutter * q + 1.0, top) ** e - 1.0)
    return b_s, b_c, b_s > b_c


def sensor_steps(last, now, step=1.0 / 48.0, limit=5):
    """1430fbf30: the (from, to) intervals handed to the sensors in one frame, and the new clock."""
    last = min(last, now)
    out = []
    while len(out) < limit and last + step <= now:
        out.append((last, last + step))
        last = last + step
    if last + step < now:
        last = now
    return out, last


def priority(type_priority, enemy, weapon, passes_filter, enemy_priority, weapon_priority, not_passing_priority):
    """Score used by the eviction (1436be6a0 for a detection, 1436be7c0 for a track)."""
    s = type_priority
    if enemy:
        s += enemy_priority
    if weapon:
        s += weapon_priority
    if not passes_filter:
        s += not_passing_priority
    return s


# ---- measurement error -------------------------------------------------------

def noise_tables(seed=0x42c5ffb1):
    """The engine's noise tables (permutation 148053f60, scalar gradients 148054770).

    Generator 143580e30 with its fixed seed, as recovered for the seeker work
    (`ir_world_inertial.h`): six draws a row, a descending shuffle, 258 entries repeated.
    """
    state = [seed & 0xffffffff]

    def lcg():
        state[0] = (state[0] * 0x41c64e6d + 0x3039) & 0xffffffff
        return state[0]

    def draw():
        return float(((lcg() >> 16) & 511) - 256) * 0.00390625

    perm, one = list(range(256)), [0.0] * 256
    for i in range(256):
        one[i] = draw()
        for _ in range(5):
            draw()
    for i in range(255, 0, -1):
        j = (lcg() >> 16) & 255
        perm[i], perm[j] = perm[j], perm[i]
    return perm + perm[:258], one + one[:258]


def noise(u, tables):
    """One-dimensional gradient noise (the fragment of action 2 at 1436b9b08)."""
    perm, one = tables
    base = math.floor(u)
    f = u - base
    i = int(base)
    left = f * one[perm[i & 255]]
    right = (f - 1.0) * one[perm[(i + 1) & 255]]
    return (right - left) * ((3.0 - 2.0 * f) * f * f) + left


ERROR_TIME_SCALE = 60.0      # 146ca5c80


def measurement_errors(seeds, t, angular_accuracy, distance_accuracy, error_speed, error_gain, tables):
    """(azimuth, elevation, range) error of a detection; seeds = the kernel's three per-object values."""
    az = error_gain * angular_accuracy * noise((seeds[0] * ERROR_TIME_SCALE + t) * error_speed, tables)
    rng = error_gain * distance_accuracy * noise((seeds[1] * ERROR_TIME_SCALE + t) * error_speed, tables)
    el = error_gain * angular_accuracy * noise((seeds[2] * ERROR_TIME_SCALE + t) * error_speed, tables)
    return az, el, rng
