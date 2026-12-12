"""Drag polar page (Leo, 2026-12-10): the whole aircraft's trimmed, power-off drag polar, CD against CL, at chosen Mach
numbers (POST /api/polar). Report only: it evaluates the solver's own aircraft force model (aircraft_model.evaluate,
the compiled copy) and changes nothing in it.

Leo's decisions (2026-12-10): "trimmed, mach can be selectable like sep contours, thrust off, configuration can be set
in aircraft settings, wing area as reference, coefficients in wind axes, no sideslip. Alpha range set in plot settings.
default is up to positive/negative aoa stall but can be manually chosen."

One point of a curve is the aircraft in steady symmetric flow:
- body angle of attack alpha, zero sideslip, zero angular rate, at the Mach number's true airspeed at the settings'
  altitude (the game's speed of sound and density there; the altitude only sets the indicated airspeed, which the
  control laws read);
- configuration from the aircraft's settings as the EM chart builds it (TrimSolver): flaps, wing sweep, loadout and
  its drag area, fuel and the centre of gravity, radiators, fixed gear;
- thrust off: no engine or propeller force or moment, no propeller wash on the wing or tail, no gyroscopic moment;
- trimmed: the elevator command (stick plus trim, within the game's own steady command range at that indicated
  airspeed) that brings the aerodynamic pitching moment about the centre of gravity to zero; ailerons and rudder
  neutral. The lift and drag of the deflected surfaces are in the coefficients. Optionally neutral instead (Leo,
  2026-12-12): the elevator command at zero too, with the pitching moment left unbalanced and reported;
- steady lag states: the wing-angle, wing-lift and body-angle histories equal their current values (the fixed point of
  the game's per-frame laws at constant flow), and the spin state is zero. Past the stall the game grows a spin state
  with time; the polar is the state before any has built up.

Coefficients: lift across and drag along the airflow (wind axes), over dynamic pressure times the wing area the game
uses for wing forces at the set sweep (the six wing panel areas).

Range: by default each curve runs between the angles where a wing half reaches the negative and the positive critical
angle of its polar (the stall); a manual range may run past them. Where no elevator command inside the range trims the
aircraft the curve stops, at the exact angle where the trim runs out. The aircraft's speed limits apply as on the EM
chart: nothing is drawn at a Mach number past the Mach limit, the flaps' Mach schedule or the sweep schedule
(`unavailable`), and a state past VNE or a flap IAS limit on its own forward indicated airspeed is left out
(`speed_limit`), so a curve just past such a limit keeps its high angle of attack part.
"""
import json
import math
import threading
import time
from functools import lru_cache

import em_solver  # activates the compiled model modules before they are imported below
from em_solver import AIRCRAFT, DEFAULTS, TrimSolver, command_allocation, settings
from aircraft_model import condition_properties, evaluate
from air_state import cache, speed_of_sound
from component_assembly import f32
from primary_controls import authority_ranges
from wing_area_normalization import intact_polars
from wing_model import drag_terms

MACH_LIMITS = (.05, 3.5)
MAX_CURVES = 8
ALPHA_LIMITS = (-89., 89.)
STEP_DEG = .25          # spacing of the drawn points
TRIM_JUMP = .25         # elevator command apart, between neighbouring drawn points, that marks another trim solution
NEAR_END = .03          # elevator command this close to the end of its range: the gap between two points is checked
END_TOLERANCE_DEG = 1e-3
MOMENT_TOLERANCE = 1e-5  # trimmed: |Cm| about the centre of gravity (wing area x mean chord) below this
COLUMNS = ('alpha_deg', 'cl', 'cd', 'elevator_deg', 'command', 'cm')
PARTS = ('wing', 'fuselage', 'horizontal_tail', 'vertical_tail', 'gear', 'radiators', 'stores', 'controls')
ZERO = (0., 0., 0.)
LOCK = threading.Lock()


DEFAULT_MACH = (.3, .6, .9)


class Polar:
    """One aircraft at its settings and one Mach number."""

    def __init__(self, solver, mach):
        self.solver = solver
        self.altitude = float(solver.config['altitude_m'])
        self.speed = float(mach) * float(speed_of_sound(self.altitude))
        # The model's own switch for the steady wing history (aircraft_model.evaluate: the wing angles of the current
        # flow, the current wing lift and body angles as the previous ones, no spin growth).
        self.model = dict(solver.model, experimental_instantaneous_aero=True)
        geometry = self.model['geometry']
        self.area = float(geometry['area'])
        self.chord = self.area / float(geometry['span'])
        self.history = dict(wing_aoa=[0., 0.], wing_cl=[0., 0.], body_angles=[0., 0.], spin=0.)
        self.evaluations = 0
        self.trimmed = {}

    def flow(self, alpha):
        radians = math.radians(alpha)
        velocity = [f32(self.speed * math.cos(radians)), f32(-self.speed * math.sin(radians)), 0.]
        return velocity, cache(velocity, self.altitude)

    def bounds(self, air):
        """The elevator commands a steady stick and trim can deliver at this indicated airspeed (em_operating)."""
        ranges = authority_ranges(self.solver.controls, air['ias_u'])
        return command_allocation(self.solver.controls, [0., 0., 0.], ranges, DEFAULTS)['bounds'][1]

    def state(self, alpha, command, flow=None):
        """The aerodynamic state at an angle of attack and an elevator command."""
        s = self.solver
        velocity, air = flow or self.flow(alpha)
        self.evaluations += 1
        r = evaluate(self.model, velocity, [0., 0., 0.], s.mass, [0., command, 0.], self.altitude, s.dt, self.history,
                     oil_radiator=s.oil_radiator, radiator=s.radiator, flaps=s.flaps, gear=s.gear, throttle=0.,
                     height_agl=1e6, engine_vectors=(ZERO, ZERO), engine_spin_factor=0., torque_gyro=False,
                     engine_wash=(0., 0.), engine_angular_momentum=ZERO, _air_state=air)
        q = .5 * float(air['density']) * float(air['speed_squared'])
        sn, cs = math.sin(math.radians(float(air['alpha']))), math.cos(math.radians(float(air['alpha'])))
        fx, fy, _ = r['raw_aero_force']
        polar = condition_properties(self.model, air['mach'], s.flaps)[1]
        angles = [float(c['aoa']) for c in r['wing']['coefficients']]
        return dict(alpha=float(alpha), command=float(f32(command)), result=r, air=air, q=q, sin=sn, cos=cs,
                    cl=(fx * sn + fy * cs) / (q * self.area), cd=-(fx * cs - fy * sn) / (q * self.area),
                    cm=float(r['raw_aero_moment'][2]) / (q * self.area * self.chord),
                    stall_margin=float(polar['aoaCritH']) - max(angles), negative_stall_margin=min(angles) - float(polar['aoaCritL']),
                    elevator_deg=float(r['controls']['tail']['left_hstab'][0]))

    def trim(self, alpha, guess=None):
        """(state, trimmed) at this angle of attack: the state whose pitching moment is zero, the root nearest to
        `guess` where there are several; where no command in the range trims it, the state at the end of the range
        with the smaller moment and False."""
        key = round(alpha, 9)
        if key in self.trimmed:return self.trimmed[key]
        flow = self.flow(alpha)
        lo, hi = map(float, self.bounds(flow[1]))
        memo = {}

        def at(c):
            c = float(f32(min(hi, max(lo, c))))
            if c not in memo:memo[c] = self.state(alpha, c, flow)
            return memo[c]

        span = hi - lo
        start = at(0. if guess is None else guess)
        bracket = None
        if start['cm'] == 0. or span <= 0.:bracket = (start, start)
        else:
            # Secant steps from the guess: along a curve the neighbouring root is a few steps away.
            a = start
            b = at(a['command'] + (.02 * span if a['command'] + .02 * span <= hi else -.02 * span))
            for _ in range(6):
                if a['cm'] * b['cm'] <= 0.:bracket = (a, b);break
                slope = (b['cm'] - a['cm']) / (b['command'] - a['command']) if b['command'] != a['command'] else 0.
                if not slope:break
                c = at(b['command'] - b['cm'] / slope)
                if c is a or c is b:break
                a, b = b, c
            if bracket is None and a['cm'] * b['cm'] <= 0.:bracket = (a, b)
        if bracket is None:
            # The whole range: its ends and seven commands between. A moment that keeps one sign and rises or falls
            # steadily across them has no zero; one that turns (a stalling tail) is scanned finely for a zero between
            # its samples. Of several sign changes, the one nearest to the guess.
            samples = [at(lo + span * i / 8.) for i in range(9)]

            def changes():
                points = sorted(memo.values(), key=lambda p: p['command'])
                return [(p, n) for p, n in zip(points, points[1:]) if p['cm'] * n['cm'] <= 0.]

            crossings = changes()
            if not crossings:
                moments = [p['cm'] for p in samples]
                steady = all(b >= a for a, b in zip(moments, moments[1:])) or all(b <= a for a, b in zip(moments, moments[1:]))
                if not steady:
                    for i in range(1, 32):at(lo + span * i / 32.)
                    crossings = changes()
            if crossings:
                bracket = min(crossings, key=lambda pair: abs(.5 * (pair[0]['command'] + pair[1]['command']) - start['command']))
        if bracket is None:
            answer = (min((at(lo), at(hi)), key=lambda p: abs(p['cm'])), False)
        else:
            a, b = bracket
            # Regula falsi with the Illinois weights, bisecting when it stalls, down to neighbouring binary32 commands.
            fa, fb, side = a['cm'], b['cm'], 0
            for _ in range(80):
                if fa == 0. or fb == 0. or abs(b['command'] - a['command']) <= 2e-7:break
                c = at((a['command'] * fb - b['command'] * fa) / (fb - fa))
                if c is a or c is b:
                    c = at(.5 * (a['command'] + b['command']))
                    if c is a or c is b:break
                if c['cm'] * b['cm'] > 0.:
                    b, fb = c, c['cm']
                    if side == -1:fa *= .5
                    side = -1
                else:
                    a, fa = c, c['cm']
                    if side == 1:fb *= .5
                    side = 1
            best = min((a, b), key=lambda p: abs(p['cm']))
            # A sign change across a jump of the moment is not a trimmed state.
            answer = (best, abs(best['cm']) <= MOMENT_TOLERANCE)
        self.trimmed[key] = answer
        return answer


def unavailable(solver, mach):
    """Why no curve is drawn at this Mach number at any angle of attack, or None: the limits that read the Mach number
    of the total airspeed, the same at every angle (the EM chart's rule, Leo's standing decision: MNE, automatic flap
    retraction by Mach and the sweep schedule read total Mach; VNE and the flap IAS limits read forward IAS and are
    judged on each state, `speed_limit`):
    - the set wing sweep is unavailable at that Mach number;
    - the Mach number is above the wing's Mach limit (Leo, 2026-12-10: VNE and the Mach limit both apply);
    - the set flap extension retracts at that Mach number or at that wing sweep (flap_model.violations with no
      indicated airspeed: the Mach schedule, the mechanism's Mach lock, the sweep dependency)."""
    from flap_model import secondary_allows, violations
    from wing_sweep import available as available_sweep
    if solver.has_sweep:
        low, high = available_sweep(solver.fm, solver.sweep_rows, mach)
        if not low - 1e-7 <= solver.model['sweep'] <= high + 1e-7:return 'Wing sweep unavailable at this Mach'
    altitude = float(solver.config['altitude_m'])
    air = cache([f32(float(mach) * float(speed_of_sound(altitude))), 0., 0.], altitude)
    strength = solver.model['geometry']['strength']
    if air['mach'] > strength['mach']:return f"Above the Mach limit ({float(strength['mach']):g})"
    sweep = solver.model['sweep'] if solver.has_sweep else None
    percent = solver.config['flaps_percent']
    if violations(solver.flap_profile, percent, 0., air['mach'], False, sweep):
        held = secondary_allows(solver.flap_profile, f32(percent / 100.), sweep)
        return 'Flaps retract at this Mach' if held else 'Flaps retract at this wing sweep'
    return None


def speed_limit(solver, state):
    """Which indicated-airspeed limit this state is beyond, or None: 'VNE' (the wing's), 'flaps retract' (automatic
    retraction or the mechanism lock) or 'flaps break' (the damage speed of the set extension). The game reads these
    on the forward indicated airspeed (body-forward airspeed x sqrt(density ratio); em_speed_limits, traced in aces.exe
    2026-10-19), which falls with the cosine of the angle of attack: a Mach number just past a limit in level flow is
    inside it at high angle of attack, as on the EM chart, whose speed edge leans for the same reason."""
    from flap_model import violations
    air = state['air']
    if air['ias_u'] > solver.model['geometry']['strength']['ias']:return 'VNE'
    reasons = violations(solver.flap_profile, solver.config['flaps_percent'], air['ias_u'], air['mach'], True,
                         solver.model['sweep'] if solver.has_sweep else None)
    if 'flap automatic retraction' in reasons:return 'flaps retract'
    if 'flap IAS limit' in reasons:return 'flaps break'
    return None


def parts(polar, state):
    """(lift, drag) coefficient shares of the aircraft's parts in this state, in PARTS order. The wing halves carry the
    game's additive drag terms (wing_model.coefficients: fuselage FuseCd, gear, radiators, control drag) along the body
    axis; they are taken out of the wing share and listed on their own."""
    s, r = polar.solver, state['result']
    sn, cs, scale = state['sin'], state['cos'], 1. / (state['q'] * polar.area)

    def wind(force):
        return (force[0] * sn + force[1] * cs) * scale, -(force[0] * cs - force[1] * sn) * scale

    forces = r['component_forces']
    shares = dict.fromkeys(PARTS, (0., 0.))

    def add(name, value):
        shares[name] = (shares[name][0] + value[0], shares[name][1] + value[1])

    wing = r['wing']
    wing_polars = intact_polars(condition_properties(polar.model, state['air']['mach'], s.flaps)[1], polar.model['geometry']['areas'])
    terms = drag_terms(polar.model['fm'], gear_position=s.gear, airbrake_position=0., oil_radiator=s.oil_radiator, radiator=s.radiator)
    for i, name in enumerate(('left_wing', 'right_wing')):
        add('wing', wind(forces[name]))
        factor = -float(wing['q'][i]) * float(wing['areas'][i]) * float(wing_polars[i]['kq'])
        control = float(r['controls']['wing'][i][3])
        for part, value in (('gear', float(terms[i]['gear']) + float(terms[i]['central_gear'])),
                            ('radiators', float(terms[i]['radiator']) + float(terms[i]['oil_radiator'])),
                            ('fuselage', float(terms[i]['fuselage'])), ('controls', control)):
            share = wind((factor * value, 0.))
            add(part, share);add('wing', (-share[0], -share[1]))
    add('fuselage', wind(forces['fuselage']))
    for name in ('left_hstab', 'right_hstab'):add('horizontal_tail', wind(forces[name]))
    add('vertical_tail', wind(forces['vstab']))
    add('stores', wind(forces['parasite']))
    return [shares[name] for name in PARTS]


def row(polar, state):
    """One state as the page gets it: COLUMNS, then the lift and the drag coefficient shares of PARTS."""
    shares = parts(polar, state)
    return [state['alpha'], state['cl'], state['cd'], state['elevator_deg'], state['command'], state['cm'],
            *(share[0] for share in shares), *(share[1] for share in shares)]


def curve(solver, mach, alpha_range, step=STEP_DEG, neutral=False):
    """One Mach number's polar: dict(mach, speed_kmh, segments: [{start, end, rows}], unavailable). A segment is an
    unbroken run of trimmed states; start/end say what ends it: 'negative stall', 'positive stall', 'elevator limit',
    'VNE', 'flaps break', 'flaps retract', 'trim jump' or 'range'. rows hold COLUMNS, then the lift and the drag
    coefficient shares of PARTS.

    Every angle of the drawn grid (whole multiples of `step`) is judged, outward from the middle, each state seeding the
    next one's trim. A segment is a run of neighbouring grid angles that all hold; an angle that does not hold always
    ends one (nothing is drawn across it), at the exact angle found between the two. Two neighbours whose trims lie far
    apart are on different trim solutions: the line is not drawn between them either.

    neutral (Leo, 2026-12-12: "add option for neutral control surface polar"): the elevator command is zero at every
    angle (stick and trim centred, the surfaces where the game puts them for that), with no trim; the pitching moment
    is whatever results, and is reported. The stall and the speed limits end such a curve as they end a trimmed one."""
    polar = Polar(solver, mach)
    result = dict(mach=float(mach), speed_kmh=polar.speed * 3.6, segments=[], unavailable=unavailable(solver, mach))
    if result['unavailable']:return result, polar
    manual = alpha_range is not None
    fixed = {}

    def judge(alpha, guess=None):
        """(state, why not) at one angle: why not is None for a point of the curve."""
        if neutral:
            key = round(alpha, 9)
            if key not in fixed:fixed[key] = polar.state(alpha, 0.)
            state, trimmed = fixed[key], True
        else:state, trimmed = polar.trim(alpha, guess)
        if not manual and state['stall_margin'] < 0.:return state, 'positive stall'
        if not manual and state['negative_stall_margin'] < 0.:return state, 'negative stall'
        limit = speed_limit(solver, state)
        if limit:return state, limit
        return state, None if trimmed else 'elevator limit'

    if manual:
        low, high = alpha_range
        middle = min(max(0, math.ceil(low / step - 1e-9)), math.floor(high / step + 1e-9))
    else:
        # The default range ends at the first stalled state on each side; it starts between the wing polar's two
        # critical angles at this Mach.
        low, high = ALPHA_LIMITS
        wing = condition_properties(polar.model, polar.flow(0.)[1]['mach'], solver.flaps)[1]
        incidence = float(polar.model['geometry']['incidence'])
        inside = float(wing['aoaCritL']) - incidence < 0. < float(wing['aoaCritH']) - incidence
        middle = 0 if inside else round((.5 * (float(wing['aoaCritL']) + float(wing['aoaCritH'])) - incidence) / step)
    found = {}
    for direction, stall in ((1, 'positive stall'), (-1, 'negative stall')):
        k = middle if direction > 0 else middle - 1
        guess = found[middle * step][0]['command'] if middle * step in found else None
        while True:
            alpha = k * step
            if alpha > high + 1e-9 or alpha < low - 1e-9:
                # A manual range's own end, where it is not a grid angle.
                end = high if direction > 0 else low
                if manual and found and min(abs(end - a) for a in found) > 1e-9:found[end] = judge(end, guess)
                break
            found[alpha] = judge(alpha, guess)
            guess = found[alpha][0]['command']
            if not manual and found[alpha][1] == stall:break
            k += direction

    def margin(state):
        """How far the trim's elevator command is from the nearer end of its range."""
        lo, hi = map(float, polar.bounds(state['air']))
        return min(state['command'] - lo, hi - state['command'])

    # Between two neighbours that both hold, the trim can still run out for less than a step where the command passes
    # close to the end of its range: the angle halfway is judged too, and is a gap in the curve if it does not hold.
    grid = sorted(found)
    for a, b in zip(grid, grid[1:]):
        (before, why_a), (after, why_b) = found[a], found[b]
        if why_a is None and why_b is None and min(margin(before), margin(after)) < NEAR_END:
            verdict = judge(.5 * (a + b), before['command'])
            if verdict[1] is not None:found[.5 * (a + b)] = verdict
    grid = sorted(found)

    def edge(a, state, b, reason):
        """The last angle of the curve between a point of it (a, with its state) and a neighbour b that is not, and
        what ends the curve there."""
        for _ in range(40):
            if abs(b - a) <= END_TOLERANCE_DEG:break
            between = .5 * (a + b)
            candidate, why = judge(between, state['command'])
            if why is None:a, state = between, candidate
            else:b, reason = between, why
        return a, state, reason

    # Runs of neighbouring angles that hold, cut where the trim jumps to another solution.
    runs = []
    for i, alpha in enumerate(grid):
        state, why = found[alpha]
        if why is not None:continue
        previous = grid[i - 1] if i else None
        joined = (runs and runs[-1][-1] == i - 1 and abs(state['command'] - found[previous][0]['command']) <= TRIM_JUMP)
        if joined:runs[-1].append(i)
        else:runs.append([i])
    for indices in runs:
        first, last = indices[0], indices[-1]
        states = [found[grid[i]][0] for i in indices]
        # What lies before the first and after the last angle: nothing (the range ends), another solution of the trim
        # (the neighbour holds too), or an angle that does not hold, with the exact end between the two.
        ends = []
        for index, neighbour in ((first, first - 1), (last, last + 1)):
            if not 0 <= neighbour < len(grid):ends.append((None, 'range'));continue
            if found[grid[neighbour]][1] is None:ends.append((None, 'trim jump'));continue
            alpha, state, reason = edge(grid[index], found[grid[index]][0], grid[neighbour], found[grid[neighbour]][1])
            ends.append((state if abs(alpha - grid[index]) > 1e-9 else None, reason))
        if ends[0][0] is not None:states.insert(0, ends[0][0])
        if ends[1][0] is not None:states.append(ends[1][0])
        result['segments'].append(dict(start=ends[0][1], end=ends[1][1], rows=[row(polar, state) for state in states]))
    if not result['segments']:
        reasons = {why for _, why in found.values() if why}
        strength = solver.model['geometry']['strength']
        result['unavailable'] = (f"Above VNE ({float(strength['ias']) * 3.6:.0f} km/h IAS)" if 'VNE' in reasons else
                                 'Flaps break at this speed' if 'flaps break' in reasons else
                                 'Flaps retract at this speed' if 'flaps retract' in reasons else
                                 'No trimmed state in this range' if 'elevator limit' in reasons else 'No state in this range')
    return result, polar


@lru_cache(maxsize=16)
def configured(name, configuration):
    """The aircraft at its settings, as the EM chart builds it; kept for the curves and the clicked points that follow.
    Nothing here changes it (a Polar works on its own copy of the model)."""
    entry = AIRCRAFT[name]
    if not entry.get('supported'):raise ValueError(entry.get('reason') or 'Aircraft not supported')
    return TrimSolver(name, settings(dict(json.loads(configuration), aircraft=[name])))


def point(name, configuration, mach, alpha, command, neutral=False):
    """The exact state at one angle of attack (a click between two drawn points): dict(row). command: the elevator
    command read off the drawn curve there, which picks the same trim where there are several; neutral: the state with
    the elevator command at zero instead of the trimmed one."""
    with LOCK:
        solver = configured(name, configuration)
        why = unavailable(solver, mach)
        if why:raise ValueError(why)
        polar = Polar(solver, mach)
        state, trimmed = (polar.state(alpha, 0.), True) if neutral else polar.trim(alpha, command)
        limit = speed_limit(solver, state)
        if limit:raise ValueError({'VNE': 'Above VNE', 'flaps break': 'Flaps break at this speed', 'flaps retract': 'Flaps retract at this speed'}[limit])
        if not trimmed:raise ValueError('No trimmed state at this angle of attack')
        return dict(row=row(polar, state))


@lru_cache(maxsize=64)
def compute(name, configuration, machs, alpha_range, neutral=False):
    entry = AIRCRAFT[name]
    started = time.perf_counter()
    with LOCK:
        solver = configured(name, configuration)
        curves, evaluations = [], 0
        for mach in machs:
            result, polar = curve(solver, mach, alpha_range, neutral=neutral)
            curves.append(result);evaluations += polar.evaluations
        geometry = solver.model['geometry']
        return dict(aircraft_id=name, name=entry['name'], altitude_m=float(solver.config['altitude_m']),
                    wing_area_m2=float(geometry['area']), mean_chord_m=float(geometry['area']) / float(geometry['span']),
                    mass_kg=float(solver.mass['mass']), flaps_percent=float(solver.config['flaps_percent']),
                    alpha_range=list(alpha_range) if alpha_range else None, controls='neutral' if neutral else 'trimmed', columns=list(COLUMNS), parts=list(PARTS),
                    curves=curves, evaluations=evaluations, elapsed_s=time.perf_counter() - started)


def request(body):
    """POST /api/polar: {aircraft, settings, mach, alpha_range}. settings: the EM page's per-aircraft settings (what its
    entries carry); mach: up to MAX_CURVES Mach numbers; alpha_range: null for stall to stall, or [low, high] in
    degrees of body angle of attack.
    controls: 'trimmed' (default) or 'neutral' (elevator command zero, no trim).
    With alpha (and one Mach number; command optional): the exact state at that angle of attack instead, {row}."""
    known = {'aircraft', 'settings', 'mach', 'alpha_range', 'alpha', 'command', 'controls'}
    if set(body) - known:raise ValueError('Unknown field: ' + ', '.join(sorted(set(body) - known)))
    name = body.get('aircraft')
    if not isinstance(name, str) or name not in AIRCRAFT:raise ValueError('Unknown aircraft')
    raw = body.get('settings', {})
    if not isinstance(raw, dict) or set(raw) & {'aircraft', 'entries', 'aircraft_settings'}:raise ValueError('settings must be one aircraft\'s settings')
    settings(dict(raw, aircraft=[name]))  # checks every key and value
    machs = body.get('mach', list(DEFAULT_MACH))
    number = lambda v: isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
    if (not isinstance(machs, list) or not 1 <= len(machs) <= MAX_CURVES or not all(number(m) and MACH_LIMITS[0] <= m <= MACH_LIMITS[1] for m in machs)
            or len(set(machs)) != len(machs)):
        raise ValueError(f'mach must be 1 to {MAX_CURVES} different Mach numbers between {MACH_LIMITS[0]} and {MACH_LIMITS[1]}')
    controls = body.get('controls', 'trimmed')
    if controls not in ('trimmed', 'neutral'):raise ValueError("controls must be 'trimmed' or 'neutral'")
    neutral = controls == 'neutral'
    configuration = json.dumps(raw, sort_keys=True)  # canonical, so equal settings share a result
    if body.get('alpha') is not None:
        alpha, command = body['alpha'], body.get('command')
        if len(machs) != 1 or not number(alpha) or not ALPHA_LIMITS[0] <= alpha <= ALPHA_LIMITS[1] or command is not None and not (number(command) and -1. <= command <= 1.):
            raise ValueError('A point needs one Mach number, an angle of attack in range and, if given, an elevator command between -1 and 1')
        return point(name, configuration, float(machs[0]), float(alpha), None if command is None else float(command), neutral)
    alpha_range = body.get('alpha_range')
    if alpha_range is not None:
        if (not isinstance(alpha_range, list) or len(alpha_range) != 2 or not all(number(a) and ALPHA_LIMITS[0] <= a <= ALPHA_LIMITS[1] for a in alpha_range)
                or alpha_range[1] - alpha_range[0] < 1.):
            raise ValueError(f'alpha_range must be two angles between {ALPHA_LIMITS[0]:g} and {ALPHA_LIMITS[1]:g} degrees, at least 1 degree apart')
        alpha_range = tuple(float(a) for a in alpha_range)
    return compute(name, configuration, tuple(sorted(float(m) for m in machs)), alpha_range, neutral)
