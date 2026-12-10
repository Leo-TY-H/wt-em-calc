"""Plane info page (Leo, 2026-11-19): key mass, aerodynamic and propulsion figures of one aircraft at its settings, its
flap speed curves and its radiator curves (report only; no solver changes).

Settings (Leo, 2026-12-10: "enable the full aircraft settings menu"): the EM page's own per-aircraft settings, as its
popup sends them (altitude, fuel, throttle, flaps, wing sweep, manual engine controls with propeller pitch and
radiators, boosters, loadout, control mode, turn direction, additional mass); every figure is calculated with them.
In the functions below `mass` is the JSON text of all of them but altitude and throttle (the name is the engine
page's, whose solver takes it and passes every key to em_solver.settings).

Radiator curves (Leo, 2026-12-10: "radiator drag and k curves"; the engine settings calculator's, engine_ratings):
each pilot-controlled radiator's factor k on the engine's cooling coefficient against its opening
(engine_ratings.radiator_factor, the game's thermal law), and the drag coefficient it adds, Aerodynamics.RadiatorCd or
OilRadiatorCd times the opening (wing_model.drag_terms).

Figures: the flight model's own values as the solver loads them (fully upgraded, as the catalog applies every
modification); masses and inertia are the solver's mass state at the settings; polar values are the wing polar the
solver evaluates at Mach 0 (flaps up and fully down).

Propulsion (Leo, 2026-12-10: "think about the most useful condition where t/w or p/w or supercharger gear switch is
calculated"): one flight condition for every row, the best climb of the Performance table: the set throttle, the
page's altitude and the best-climb speed, in 1 g level flight. Power (all engines' shaft power) and thrust are that
solved state's, over the mass at the settings (thrust for every aircraft, a propeller aircraft's being its propeller
thrust; power for propeller aircraft). The supercharger gear changes are where the game's automatic gear
selection shifts along a climb held at that best-climb IAS and throttle (the engine page's own engine state at each
altitude and the true airspeed of that IAS there), found to 10 m; they do not depend on the page's altitude.

Flap speeds, in indicated airspeed at the page's altitude; only the limits that apply are drawn (Leo, 2026-11-19: "use
whatever limits that apply. for example on adf only the auto flap schedule apply"; "extension schedule and retraction
schedule are not necessarily the same"):
- holding an extension: the lower of the automatic retraction (flap_model: the actuator target capped by flapsLimByIas,
  flapsLimByMach and the mechanism lock) and the critical speed where the flaps break (Mass.FlapsDestructionIndSpeedP*,
  checked by the game above 5% extension); each drawn only where it is the lower one;
- extending: the speed where the flaps' outward travel stops (dvFlapsOut reaching zero, flap_model.deployment_speed_limit;
  flaps already out stay out), drawn below the holding limit.

Performance (Leo, 2026-12-10: "top speed in level flight, best climb rate and speed for it, best sustained turn rate,
stall speed"), at the aircraft's settings and the page's altitude, flaps up unless said:
- top speed, best climb and stall speed come from the engine page's 1 g level-flight curve (engine_performance, the EM
  plotter's point solve with the Instructor off, so it ends at the real stall): top speed where its SEP falls to zero
  (the aircraft's own speed limit where it is still positive there); best climb the highest of min(SEP, airspeed), the
  steady climb rate while SEP is below the airspeed and a vertical climb above it; stall the lowest speed that holds
  1 g at the set throttle, flaps up and fully down;
- best sustained turn is the highest turn rate with SEP at or above zero on the EM diagram itself (em_march_chart at the
  EM page's defaults, Mouse aim): the peak of its SEP 0 contour or of the boundary where SEP is still positive.

A flap efficiency score (lift gain over drag gain at the Instructor's full pull) was built and removed the same day
(Leo, 2026-11-19: "just remove this feature"); it is in the branch history before this commit.
"""
import json
import math
import time
from functools import lru_cache

from component_assembly import f32
from em_solver import AIRCRAFT, settings

PROPS = ('piston', 'turboprop', 'mixed')


def solver(name, altitude, throttle, mass='{}'):
    """The EM chart's solver at these settings, as engine_performance.solver builds it, with the compiled evaluator."""
    import em_march_native
    from em_stationary_baseline import BaselineSolver
    extra = dict(json.loads(mass), altitude_m=float(altitude), throttle=throttle / 100., afterburner=throttle > 100.)
    chart = BaselineSolver(name, settings(dict(aircraft=[name], sideslip_recovery=False, **extra)))
    em_march_native.attach(chart)
    return chart


def scalar(value, default=None):
    if isinstance(value, list):value = value[0] if value else default
    return default if value is None else value


# ---- Flap curves ----------------------------------------------------------------------------

def ias_factor(altitude):
    """Indicated over true airspeed at an altitude (the game's forward IAS of level flow)."""
    from air_state import cache
    return float(cache([1., 0., 0.], altitude)['ias_u'])


def holding_limit(profile, percent, altitude):
    """(IAS km/h, kind) of the lowest limit on holding an extension at this altitude: kind 'retraction' (automatic, by
    forward IAS: flapsLimByIas or mechLockIas), 'retraction_mach' (automatic, by the Mach of the total airspeed:
    flapsLimByMach or mechLockMachNumber, placed at the IAS of that Mach in level flow at this altitude) or 'critical'
    (the flaps break, by forward IAS); (None, None) where none applies. The game's own quantities (flap_model,
    em_speed_limits: aces.exe traced 2026-10-19)."""
    from air_state import speed_of_sound
    from flap_model import limits
    row = limits(profile, percent)
    if row is None:return None, None
    mach_to_ias = float(speed_of_sound(altitude)) * 3.6 * ias_factor(altitude)
    candidates = (([(float(row['automatic_ias_kmh']), 'retraction')] if row['automatic_ias_kmh'] is not None else [])
                  + ([(float(row['automatic_mach']) * mach_to_ias, 'retraction_mach')] if row['automatic_mach'] is not None else [])
                  + ([(float(row['destruction_ias_kmh']), 'critical')] if row['damage'] else []))
    return min(candidates) if candidates else (None, None)


def flap_limits(profile, altitude):
    """(segments, detents) for the flap speeds chart: segments [{kind, points: [[ias_kmh, percent], ...]}] of the limits
    that apply (kind 'retraction' | 'retraction_mach' | 'critical' | 'extension'); detents {combat|takeoff|landing:
    percent}."""
    from flap_model import deployment_speed_limit
    if not profile['available']:return [], {}
    segments = []
    # Every half percent from fully out down to (nearly) in; a change of the lower limit starts a new segment at the
    # same point so the lines meet.
    for i in range(200, -1, -1):
        percent = max(.5 * i, 1e-3)
        speed, kind = holding_limit(profile, percent, altitude)
        if kind is None:continue
        point = [float(speed), .5 * i]
        if segments and segments[-1]['kind'] != kind and abs(segments[-1]['points'][-1][1] - point[1]) <= .5:
            segments[-1]['points'].append(point)
        if not segments or segments[-1]['kind'] != kind:segments.append(dict(kind=kind, points=[]))
        segments[-1]['points'].append(point)
    for segment in segments:
        # Straight runs keep only their ends.
        pts, kept = segment['points'], []
        for j, q in enumerate(pts):
            if 0 < j < len(pts) - 1:
                (x0, y0), (x1, y1) = kept[-1], pts[j + 1]
                # within 0.02 km/h or percent of the straight line between its neighbours (the speeds are binary32)
                if abs((q[0] - x0) * (y1 - y0) - (q[1] - y0) * (x1 - x0)) <= .02 * math.hypot(x1 - x0, y1 - y0):continue
            kept.append(q)
        segment['points'] = kept
    stop = deployment_speed_limit(profile.get('deployment_rate_curve'))
    if stop is not None:
        # Extensions that can be held at the speed where outward travel stops: the line runs up to the highest.
        held = [.5 * i for i in range(1, 201) if (lambda v: v is None or v > stop)(holding_limit(profile, .5 * i, altitude)[0])]
        if held:segments.append(dict(kind='extension', points=[[float(stop), 0.], [float(stop), max(held)]]))
    return segments, {k: v for k, v in profile['modes'].items() if v is not None}


# ---- Figures --------------------------------------------------------------------------------

def figure(label, value, unit='', digits=0, note=None, signed=False):
    """One table row: value a number, a list of numbers (shown a / b) or text; None leaves the row out. Labels are the
    same for every aircraft (the page lines rows up by label); note: a short remark shown after the value; signed:
    the page writes each number with its sign (+12.9 / −6.3)."""
    if value is None or isinstance(value, list) and all(v is None for v in value):return None
    if isinstance(value, list):value = [None if v is None else float(v) for v in value]
    elif not isinstance(value, str):value = float(value)
    return dict(label=label, value=value, unit=unit, digits=digits, **({'note': note} if note else {}), **({'signed': True} if signed else {}))


def section(title, rows):
    return dict(title=title, rows=[r for r in rows if r is not None])


def mass_figures(chart, entry):
    m, fm_mass, area = chart.mass, chart.fm['Mass'], float(chart.model['geometry']['area'])
    total, fuel, payload, extra = (float(m[k]) for k in ('mass', 'fuel_mass', 'payload_mass', 'additional_mass_kg'))
    empty = float(scalar(fm_mass.get('EmptyMass'), 0.))
    rest = total - empty - fuel - payload - extra
    # Whole kilograms where the value is whole, else one decimal (Leo, 2026-12-10: more precision where needed).
    kg = lambda label, value, **more: figure(label, value, 'kg', 0 if value is None or abs(value - round(value)) < .05 else 1, **more)
    return section('MASS', [
        kg('Empty', empty),
        kg('Crew and oil', rest if rest > .05 else None),
        kg('Fuel', fuel, note=f"{chart.config['fuel_percent']:g}%"),
        kg('Fuel capacity', entry.get('fuel_capacity')),
        kg('Weapons and ammunition', payload if payload > 0. else None),
        kg('Additional', extra if extra > 0. else None),
        kg('Total', total),
        figure('Wing loading', total / area if area > 0. else None, 'kg/m²', 1)])


def polar_at(chart, flaps):
    from aircraft_model import condition_properties
    return condition_properties(chart.model, f32(0.), flaps)[1]


def instructor_multiplier(chart):
    """The Instructor's share of the critical AoA in Mouse aim (instructor_protection.angle_targets, mode lane)."""
    from instructor_chart_inputs import GAMEPLAY
    props = dict(GAMEPLAY['propsDefault']);props.update(chart.fm.get('Instructor', {}))
    critical = [float(v) for v in props.get('critMult', [-1., -1.])]
    return .8 if critical[0] < 0. else critical[0]


def aerodynamic_figures(chart, entry):
    g = chart.model['geometry']
    span, area = float(g['span']), float(g['area'])
    clean, full = polar_at(chart, 0.), polar_at(chart, 1.) if entry.get('has_flaps') else None
    pair = lambda f: [f(clean)] + ([f(full)] if full is not None else [])
    suffix = ' · clean / full flaps'
    share = instructor_multiplier(chart)
    return section('AERODYNAMICS', [
        figure('Wing area', area, 'm²', 2),
        figure('Wingspan', span, 'm', 2),
        figure('Critical AoA' + suffix, pair(lambda p: float(p['aoaCritH'])), '°', 1),
        figure('Instructor AoA' + suffix, pair(lambda p: share * float(p['aoaCritH'])), '°', 1)])


def limit_figures(chart, entry, profile, overload):
    """overload: (load factor where a wing half reaches its critical force, True where a solved turn reaches it) from
    the EM chart of these settings (wing_overload), or None."""
    from flap_model import destruction_speed
    strength, fm_mass = chart.model['geometry']['strength'], chart.fm['Mass']
    props = chart.fm.get('Instructor') or {}
    gear = scalar(fm_mass.get('GearDestructionIndSpeed'))
    low, high = (float(v) for v in strength['force'])
    rows = [figure('VNE', float(strength['ias']) * 3.6, 'km/h IAS'),
            figure('Mach limit', float(strength['mach']), '', 2),
            # The game's limit is one wing half's body-normal force (CritOverload, N), at the set wing sweep.
            figure('Wing critical force', [high / 1000., low / 1000.], 'kN per wing', 1, signed=True),
            # The same limit as a load factor at these settings; the negative side by the two forces' ratio.
            # Signed (Leo, 2026-12-10, read the unsigned negative-g value as the limit).
            figure('Wing critical overload', [overload[0], overload[0] * low / high] if overload and high > 0. else None, 'g', 1, signed=True,
                   note=None if not overload or overload[1] else 'beyond full pull'),
            figure('Instructor load limit', [float(props['loadFactorLimit'][1]), float(props['loadFactorLimit'][0])]
                   if props.get('limitLoadfactor') and props.get('loadFactorLimit') else None, 'g', 1, signed=True),
            figure('Gear limit', gear if gear and gear > 0. else None, 'km/h IAS')]
    if profile['available']:
        for mode in ('combat', 'takeoff', 'landing'):
            percent = profile['modes'].get(mode)
            if percent is not None:
                rows.append(figure(f'Flaps critical · {mode}', float(destruction_speed(profile, percent / 100.)) * 3.6, 'km/h IAS', note=f'{percent:g}%'))
    return section('LIMITS', rows)


LEVEL_STEP = {True: 10., False: 20.}   # km/h between the first level-flight states: propeller aircraft, jets
LEVEL_EDGE = .5     # km/h: where level flight begins and ends
LEVEL_MISSES = 3    # unsolved states in a row that end the search on one side (a state that fails costs 10 to 30 solved ones)
LEVEL_CLIMB = 1.    # km/h: the best climb speed


def level_flight(name, altitude, throttle, pitch, mass, speeds, ends_only=False):
    """What the tables read from 1 g level flight over true airspeed: dict(slow, fast: the states where level flight
    begins and ends, top: the top speed in km/h or None, limited: the top speed is the speed limit, best: the best
    climb state), or None where there is no level flight. ends_only: slow and fast alone.

    The states are the engine page's level-flight states (the same point solve in the compiled engine, seeded from the
    nearest solved one, the same more-thrust rule, kept in the same store), but only those the figures need (Leo,
    2026-12-10: faster): one every LEVEL_STEP outward from a state that converges cold, each side until LEVEL_MISSES
    in a row find no level flight, then the two ends closed in on to LEVEL_EDGE, SEP 0 closed in on from
    its two sides, and the best climb from the best state outward by halved steps down to LEVEL_CLIMB. The engine
    page's whole curve has a state every 2 km/h (5 for jets): about 5 times the solves."""
    import engine_performance as ep
    altitude, throttle = float(altitude), float(throttle)
    _, prop = ep.admitted(name, throttle, pitch)
    spec = (name, throttle, pitch, mass, True, None)
    good = lambda r:bool(r.get('solved')) and r.get('ps_mps') is not None
    climb = lambda r:min(r['ps_mps'], r['speed_kmh'] / 3.6)
    with ep.LOCK:
        low, high = ep.within_limit(ep.solver(name, altitude, throttle, pitch, mass), speeds)
        if prop:low = max(low, 5.)   # a propeller needs inflow
        if high <= low:return None
        n = max(1, math.ceil((high - low) / LEVEL_STEP[prop] - 1e-9))
        xs = [low + (high - low) * i / n for i in range(n + 1)]
        at = ep.sweep_at(spec, 'speed', altitude, ep.points(spec[:5] + ('speed', altitude)))
        # Outward from a state that converges cold, each side until LEVEL_MISSES states in a row have no level flight.
        rows = [None] * len(xs)
        for start in ep.starts('speed', prop):
            first = min(range(len(xs)), key=lambda i:abs(xs[i] - start))
            if rows[first] is None:rows[first] = at(xs[first])
            if good(rows[first]):break
        else:rows = None
        if rows is None:rows = ep.march(xs, at, ep.starts('speed', prop), ep.blank('speed', altitude))   # the engine page's own search
        else:
            for side in (range(first + 1, len(xs)), range(first - 1, -1, -1)):
                misses = 0
                for i in side:
                    if misses >= LEVEL_MISSES:break
                    if rows[i] is None:rows[i] = at(xs[i])
                    misses = 0 if good(rows[i]) else misses + 1
            rows = [r if r is not None else dict(altitude_m=altitude, speed_kmh=x, solved=False) for r, x in zip(rows, xs)]
        if prop and ep.FAST_LEVEL:rows = ep.settle_level(rows, at, ep.PLACE['speed'])
        solved = [i for i, r in enumerate(rows) if good(r)]
        if not solved:return None
        def end(row, outside):
            """The last level state towards an unsolved speed."""
            inside = row['speed_kmh']
            while abs(outside - inside) > LEVEL_EDGE:
                middle = .5 * (inside + outside)
                here = at(middle)
                if good(here):inside, row = middle, here
                else:outside = middle
            return row
        curve = [rows[i] for i in solved]
        if solved[0] > 0:curve[0] = end(curve[0], xs[solved[0] - 1])
        if solved[-1] < len(rows) - 1:
            fast = end(curve[-1], xs[solved[-1] + 1])
            if fast is not curve[-1]:curve.append(fast)
        out = dict(slow=curve[0], fast=curve[-1], top=None, limited=False, best=None)
        climbing = [i for i, r in enumerate(curve) if r['ps_mps'] >= 0.]
        if ends_only or not climbing:return out
        i = climbing[-1]
        if i + 1 < len(curve):
            a, b = curve[i], curve[i + 1]
            for _ in range(4):
                width = b['speed_kmh'] - a['speed_kmh']
                if width <= .02 or a['ps_mps'] - b['ps_mps'] <= 0.:break
                x = a['speed_kmh'] + min(.95, max(.05, a['ps_mps'] / (a['ps_mps'] - b['ps_mps']))) * width
                here = at(x)
                if not good(here):break
                if here['ps_mps'] >= 0.:a = here
                else:b = here
            out['top'] = a['speed_kmh'] + (b['speed_kmh'] - a['speed_kmh']) * a['ps_mps'] / (a['ps_mps'] - b['ps_mps'])
        else:out.update(top=curve[i]['speed_kmh'], limited=True)
        best, reach = max(curve, key=climb), .5 * LEVEL_STEP[prop]
        while reach >= LEVEL_CLIMB:
            beside = [at(x) for x in (best['speed_kmh'] - reach, best['speed_kmh'] + reach) if curve[0]['speed_kmh'] <= x <= curve[-1]['speed_kmh']]
            best = max([best] + [r for r in beside if good(r)], key=climb)
            reach *= .5
        out['best'] = best
        return out


def sustained_turn(name, altitude, throttle, mass, top_kmh):
    """((turn rate deg/s, true airspeed km/h) of the best sustained turn on the EM diagram or None, wing_overload of
    the same chart or None)."""
    import em_march_chart
    from em_solver import aircraft_settings
    config = settings(dict(aircraft=[name], altitude_m=float(altitude), throttle=throttle / 100., afterburner=throttle > 100.,
                           speed_max_kmh=float(min(4000., max(300., math.ceil(top_kmh / 10.) * 10. + 50.))),
                           # Only what the figures read: the boundary and the SEP 0 line (the other contour levels and
                           # the fine drawing surface are the EM page's), at the EM page's tolerance.
                           sep_contour_levels_mps=[0.], surface_resolution=201, **json.loads(mass)))
    # Only the march chart: an aircraft outside it would run the slow sampler.
    if not em_march_chart.eligible(aircraft_settings(config, name))[0]:return None, None
    data = em_march_chart.compute(config)
    aircraft = next((a for a in data['aircraft'] if a.get('chart_solver', 'march') == 'march'), None)
    if aircraft is None or not aircraft.get('columns'):return None, None
    em_march_chart.enrich(data, aircraft)
    curve = aircraft.get('sustained_curve') or {}
    best = [(y, x) for x, y in zip(curve.get('x', ()), curve.get('y', ())) if x is not None and y is not None]
    # Where SEP is still positive on the boundary the boundary itself is sustained.
    for column in aircraft['columns']:
        b = column.get('boundary')
        if b and b.get('valid') and b.get('ps_mps') is not None and b['ps_mps'] >= 0.:best.append((float(b['turn_dps']), float(column['speed_kmh'])))
    return (max(best) if best else None), wing_overload(aircraft)


def wing_overload(aircraft):
    """(load factor, reached) where a wing half reaches its critical force at these settings, from the EM chart's
    boundary states (each carries wing_load_ratios, the wing halves' body-normal force over CritOverload, as the game's
    own ratio). reached True: the boundary itself is the wing limit somewhere (ratio 1; the lowest such load factor).
    Otherwise the pull ends earlier at every speed (Instructor, stick or stall): the state nearest the wing limit is
    scaled to ratio 1, the wing force growing in proportion to the load factor."""
    states = [(max(b['wing_load_ratios']), float(b['load_g'])) for b in (c.get('boundary') for c in aircraft['columns'])
              if b and b.get('wing_load_ratios') and b.get('load_g')]
    states = [(ratio, load) for ratio, load in states if ratio > 0. and load > 1.]
    if not states:return None
    reached = [load / ratio for ratio, load in states if ratio >= .995]
    if reached:return min(reached), True
    ratio, load = max(states)
    return load / ratio, False


def performance_figures(name, altitude, throttle, pitch, mass, has_flaps, lock):
    """(section, best-climb row, wing overload): top speed, best climb, best sustained turn and stall speed; a row is left out where
    its calculation finds nothing. lock: the solver lock, held here only around the EM chart (the level-flight sweeps
    hold it themselves). The best-climb row is the level-flight state the Propulsion table reads, or None."""
    rows = []
    try:level = level_flight(name, altitude, throttle, pitch, mass, (0., 4000.))
    except ValueError:level = None
    top = best = None
    if level and level['top'] is not None:
        top, best = level['top'], level['best']
        rows.append(figure('Top speed', top, 'km/h TAS', note='speed limit' if level['limited'] else None))
        rows.append(figure('Best climb rate', min(best['ps_mps'], best['speed_kmh'] / 3.6), 'm/s', 1, note=f"at {best['ias_kmh']:,.0f} km/h IAS"))
    try:
        with lock:turn, overload = sustained_turn(name, altitude, throttle, mass, top or 1300.)
    except (ValueError, KeyError, IndexError):turn = overload = None
    if turn:rows.append(figure('Best sustained turn', turn[0], '°/s', 1, note=f'at {turn[1]:,.0f} km/h TAS'))
    if level:
        # Flaps up and fully down whatever the flap setting: the states above where it is that setting, else a short search.
        selected, stall = float(json.loads(mass).get('flaps_percent', 0.)), []
        for flaps in (0., 100.) if has_flaps else (0.,):
            if flaps == selected:
                stall.append(level['slow']['ias_kmh'])
                continue
            try:other = level_flight(name, altitude, throttle, pitch, json.dumps(dict(json.loads(mass), flaps_percent=flaps), sort_keys=True),
                                     (0., math.ceil(level['slow']['speed_kmh'] * 1.3 + 30.)), ends_only=True)
            except ValueError:other = None
            stall.append(other['slow']['ias_kmh'] if other else None)
        rows.append(figure('Stall speed · clean / full flaps', stall, 'km/h IAS'))
    return section('PERFORMANCE', rows), best, overload


GEAR_TOP_M = 15000


GEAR_COARSE_M = 1000   # altitude step of the first pass of the gear switch curves
GEAR_FINE_M = 200      # altitude step where a switch lies
GEAR_SPEED_KMH = 25    # true-airspeed step a row is first read at; a switch is then placed within 1 km/h
GEAR_HOLE_KMH = 5      # a switch may lie across this many speeds without a state
GEAR_LOW_IAS = 100.    # the curves start at the stall speed, or here where that is not known
GEAR_END_M = 50        # the switch at the slowest speed is placed within this many metres
GEAR_TOP_TAS = 800     # and end at the VNE or this true airspeed (the engine page's settled rows reach it)


def staged(chart):
    """The most supercharger gears an engine of this aircraft has."""
    from jet_catalog import engines
    return max((int(scalar(e.get('Compressor', {}).get('NumSteps'), 1)) for _, e in engines(chart.fm)), default=1)


def gear_curves(name, throttle, pitch, mass, stages, low_ias_kmh, vne_ias_kmh):
    """Where the supercharger changes gear, as altitude against indicated airspeed (Leo, 2026-12-10: the switch depends
    on more than altitude; throttle and propeller pitch are the popup's): [dict(gear, ias_kmh, altitude_m)], gear the
    one in use above the line, the points in rising altitude, from low_ias_kmh (the stall speed) to the VNE.

    The game takes the gear with the higher score at the intake pressure, which the ram air of the flight speed
    raises: at one altitude the higher gear is in use below a speed and the lower one above it. Each point is read
    from the engine page's settled row of its altitude (every whole km/h solved, the nose on the flight path, automatic
    gear selection): the row is read every GEAR_SPEED_KMH and a drop to a lower gear between two readings placed
    within 1 km/h.
    Altitudes every GEAR_COARSE_M up to the one where the last gear is in use at every speed, every GEAR_FINE_M
    between two of them that differ, and the switch at the slowest speed; nothing between the points is solved (the
    page joins them with straight lines and hovers the points only)."""
    import engine_performance as ep
    throttle = float(throttle)
    entry, _ = ep.admitted(name, throttle, pitch)
    levers, kept = [], {}
    def reader(height):
        """gear(tas) of an altitude's settled row: the compiled loop's states read as the engine page reads a clicked
        point (`engine_performance._row_point`), without that call's set-up at every reading; through the page's own
        point call where the compiled loop is not available."""
        if height not in kept:
            with ep.LOCK:
                try:at = ep._exact_row(name, entry, throttle, pitch, mass, int(height), 5, GEAR_TOP_TAS)
                except (ValueError, ArithmeticError):at = None
                if at is not None and not levers:levers.append(ep.mixture_levers(at.view))
            def gear(tas):
                if at is not None:   # the settled row's own state there, or none
                    with ep.LOCK:
                        try:r = ep._full_row(at, int(height), int(tas), None, levers[0])
                        except (ValueError, ArithmeticError):return None
                else:
                    try:r = ep.point(name, float(height), float(tas), throttle, pitch, None, 'speed', False, mass)
                    except ValueError:return None
                return max(r['gear']) if r and r.get('solved') and r.get('gear') else None
            if len(kept) > 8:kept.clear()   # the engine page keeps 8 rows
            kept[height] = gear
        return kept[height]
    def row(height):
        factor, gear = ias_factor(float(height)), reader(height)
        low, high = math.ceil(low_ias_kmh / factor), min(GEAR_TOP_TAS, math.floor(vne_ias_kmh / factor))
        read = [(tas, gear(tas)) for tas in sorted({*range(low, high + 1, GEAR_SPEED_KMH), high})] if high > low else []
        read = [(tas, g) for tas, g in read if g is not None]
        # A gear's switch is where the row first leaves it for a lower gear, going up in speed from the gear in use at
        # the row's slowest speed. A return to a higher gear further on is not a switch: near a switch the settled row
        # can hold short bands of the other gear (La-7 at 3,400 m: gear 2 to 173 km/h, and again 227 to 241 km/h).
        changes, floor = [], read[0][1] if read else None
        for (a, _), (b, gb) in zip(read, read[1:]):
            while gb < floor:
                lower, at = gb, b
                while at - a > 1:
                    # The solved speed nearest the middle: single speeds without a state lie right at a switch
                    # (Hornet Mk.III at 50% throttle, 1,400 m: none at 666 km/h, gear 2 below it and gear 1 above).
                    here = middle = None
                    for middle in sorted(range(a + 1, at), key=lambda x:abs(x - .5 * (a + at))):
                        here = gear(middle)
                        if here is not None:break
                    if here is None:break
                    if here >= floor:a = middle
                    else:at, lower = middle, here
                if at - a > GEAR_HOLE_KMH:break
                changes += [(g, .5 * (a + at) * factor) for g in range(lower + 1, floor + 1)]
                floor, a = lower, at
            floor = min(floor, gb)
        return {g for _, g in read}, changes
    rows = {}
    for height in range(0, GEAR_TOP_M + 1, GEAR_COARSE_M):
        rows[height] = row(height)
        if not rows[height][0] or rows[height][0] == {stages}:break
    for low, high in zip(sorted(rows), sorted(rows)[1:]):
        if rows[low][0] == rows[high][0] and len(rows[low][0]) == 1:continue
        # From the end that holds a switch towards the other, up to the first step that is in the other end's one
        # gear at every speed: nothing lies beyond it.
        heights, other = list(range(low + GEAR_FINE_M, high, GEAR_FINE_M)), high
        if rows[high][1] and not rows[low][1]:heights, other = heights[::-1], low
        for height in heights:
            rows[height] = row(height)
            if len(rows[height][0]) == 1 and rows[height][0] == rows[other][0]:break
    curves = {}
    for height in sorted(rows):
        for gear, ias in rows[height][1]:curves.setdefault(gear, []).append((ias, float(height)))
    out = [dict(gear=gear, ias_kmh=[i for i, _ in points], altitude_m=[h for _, h in points]) for gear, points in sorted(curves.items())]
    # Each curve starts at the slowest speed: its switch there lies within one step below the lowest altitude that
    # holds one, and is placed within GEAR_END_M.
    for curve in out:
        if curve['ias_kmh'][0] <= low_ias_kmh + 1.:continue
        b = int(curve['altitude_m'][0]);a = max(0, b - GEAR_FINE_M)
        at = lambda height:reader(height)(round(low_ias_kmh / ias_factor(float(height))))
        below = at(a)
        if below is None or below >= curve['gear']:continue
        while b - a > GEAR_END_M:
            middle = (a + b) // 2
            here = at(middle)
            if here is None:break
            if here < curve['gear']:a = middle
            else:b = middle
        if b - a <= GEAR_END_M and .5 * (a + b) < curve['altitude_m'][0]:
            curve['ias_kmh'].insert(0, float(low_ias_kmh));curve['altitude_m'].insert(0, .5 * (a + b))
    return out


def gear_changes(curves, ias_kmh):
    """[(gear number, altitude in m where it takes over)] along a climb at this IAS: read from the gear switch curves
    (gear_curves), along the straight line between the two solved points this IAS lies between, to 10 m (the switch
    itself is not sharper: near it the settled states hold short bands of the other gear). A gear whose curve does not
    reach this IAS is left out."""
    out = []
    for curve in curves:
        points = list(zip(curve['ias_kmh'], curve['altitude_m']))
        span = next(((p, q) for p, q in zip(points, points[1:]) if p[0] <= ias_kmh <= q[0] and q[0] > p[0]), None)
        if span is None:continue
        (i0, h0), (i1, h1) = span
        out.append((curve['gear'], round((h0 + (h1 - h0) * (ias_kmh - i0) / (i1 - i0)) / 10.) * 10.))
    return out


def propulsion_figures(chart, entry, name, throttle, pitch, mass, best, curves):
    """Power or thrust and its ratio to weight in the best-climb state, and the supercharger gear changes of that climb
    (curves: gear_curves of these settings)."""
    if best is None:return section('PROPULSION AT BEST CLIMB SPEED', [])
    total, rows = float(chart.mass['mass']), []
    power, thrust = best.get('power_hp'), best.get('thrust_kgf')
    # Thrust for every aircraft (propeller thrust for props), so jets and props compare on one row.
    if thrust is not None:rows += [figure('Thrust', thrust, 'kgf'), figure('Thrust / weight', thrust / total, '', 2)]
    if entry['propulsion'] in PROPS and power:
        rows += [figure('Power', power, 'hp'), figure('Power / weight', power / total, 'hp/kg', 3)]
        for gear, height in gear_changes(curves, best['ias_kmh']):rows.append(figure(f'Supercharger gear {gear} from', height, 'm'))
    return section('PROPULSION AT BEST CLIMB SPEED', rows)


def radiators(name):
    """The radiator curves of one aircraft: dict(opening_percent, curves: [{channel 'water' | 'oil', label, factor: k per
    opening, drag: the drag coefficient per opening}]) for every radiator the pilot controls, or None without one."""
    from engine_ratings import DATA_ERRORS, limits
    try:result = limits(name)
    except (OSError, *DATA_ERRORS):return None
    cd, curves, seen = result.get('radiator_cd') or [None, None], [], set()
    for engine in result.get('engines', ()):
        radiator = engine.get('radiator')
        if not radiator:continue
        for n, channel in enumerate(radiator['channels']):
            factor = [float(v) for v in radiator['factor'][n]]
            label = engine['channels'][channel]['label']
            # Engines that differ only elsewhere draw one line per radiator.
            identity = (channel, label, tuple(factor))
            if identity in seen:continue
            seen.add(identity)
            drag = None if cd[channel] is None else [float(cd[channel]) * x / 100. for x in radiator['opening_percent']]
            curves.append(dict(channel='oil' if channel else 'water', label=label, factor=factor, drag=drag))
    if not curves:return None
    return dict(opening_percent=[float(x) for x in next(e['radiator'] for e in result['engines'] if e.get('radiator'))['opening_percent']], curves=curves)


@lru_cache(maxsize=64)
def compute(name, altitude, throttle, pitch=None, mass='{}'):
    from engine_performance import LOCK
    entry = AIRCRAFT[name]
    if not entry.get('supported'):raise ValueError(entry.get('reason') or 'Aircraft not supported')
    started = time.perf_counter()
    # The level-flight sweeps take the engine page's lock themselves (it is not re-entrant); the rest runs under it here.
    performance, best, overload = performance_figures(name, altitude, throttle, pitch, mass, bool(entry.get('has_flaps')), LOCK)
    with LOCK:chart = solver(name, altitude, throttle, mass)
    stages = staged(chart) if entry['propulsion'] in PROPS else 1
    stall = next((v for r in performance['rows'] if r['label'].startswith('Stall speed') for v in sorted(x for x in r['value'] if x)), GEAR_LOW_IAS)
    try:gears = gear_curves(name, throttle, pitch, mass, stages, float(stall), float(chart.model['geometry']['strength']['ias']) * 3.6) if stages > 1 else []
    except (ValueError, KeyError, IndexError):gears = []
    propulsion = propulsion_figures(chart, entry, name, throttle, pitch, mass, best, gears)
    with LOCK:
        profile = entry['flaps']
        limits, detents = flap_limits(profile, altitude)
        from air_state import speed_of_sound
        return dict(aircraft_id=name, name=entry['name'], propulsion=entry['propulsion'], altitude_m=altitude, throttle_percent=throttle,
                    mass_kg=float(chart.mass['mass']),
                    sections=[s for s in (performance, propulsion, mass_figures(chart, entry), aerodynamic_figures(chart, entry),
                                          limit_figures(chart, entry, profile, overload)) if s['rows']],
                    flaps=dict(available=bool(profile['available']), limits=limits, detents=detents,
                               ias_per_mach=float(speed_of_sound(altitude)) * 3.6 * ias_factor(altitude)),
                    gears=gears, radiators=radiators(name) if entry['propulsion'] in PROPS else None, elapsed_s=time.perf_counter() - started)


def request(body):
    """POST /api/plane: {aircraft, settings}: settings are the EM page's per-aircraft settings (what its entries carry:
    altitude_m, throttle as a lever fraction with afterburner, fuel_percent, flaps_percent, sweep_percent, the manual
    engine controls, boosters, loadout, control mode switches, turn_direction, extra_mass_kg, ...)."""
    known = {'aircraft', 'settings'}
    if set(body) - known:raise ValueError('Unknown field: ' + ', '.join(sorted(set(body) - known)))
    name = body.get('aircraft')
    if not isinstance(name, str) or name not in AIRCRAFT:raise ValueError('Unknown aircraft')
    raw = body.get('settings', {})
    if not isinstance(raw, dict) or set(raw) & {'aircraft', 'entries', 'aircraft_settings'}:raise ValueError('settings must be one aircraft\'s settings')
    # settings() checks every key and value (ValueError); the solvers then build from the same keys.
    config = settings(dict(raw, aircraft=[name]))
    altitude, throttle = float(config['altitude_m']), float(config['throttle']) * 100.
    from engine_performance import without_wep
    if throttle > 100. and name in without_wep():raise ValueError('This aircraft has no WEP: throttle up to 100%')
    # The manual propeller setting as the engine page asks for it: only with manual engine controls, automatic control
    # off and a lever on this aircraft.
    lever = bool(AIRCRAFT[name].get('manual_controls', {}).get('propeller_pitch'))
    pitch = (float(config['propeller_pitch_percent']) if lever and config.get('manual_engine_controls') and not config.get('propeller_pitch_auto', True)
             else None)
    extra = {k: v for k, v in raw.items() if k not in ('altitude_m', 'throttle', 'afterburner')}
    # The text is canonical so equal settings share a result.
    return compute(name, altitude, throttle, pitch, json.dumps(extra, sort_keys=True))
