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


def level_curve(name, altitude, throttle, pitch, mass, speeds):
    """The solved rows of the engine page's 1 g level-flight sweep over true airspeed (its refinement follows SEP).
    pitch: the manual propeller setting in percent, or None for automatic control (as the engine page asks)."""
    from engine_performance import compute as engine_sweep
    result = engine_sweep(name, float(altitude), 300., float(throttle), pitch, None, 'speed', True, mass, None, speeds, 'sep')
    return [r for r in result['modes'][0]['speed'] if r.get('solved') and r.get('ps_mps') is not None]


def sustained_turn(name, altitude, throttle, mass, top_kmh):
    """((turn rate deg/s, true airspeed km/h) of the best sustained turn on the EM diagram or None, wing_overload of
    the same chart or None)."""
    import em_march_chart
    from em_solver import aircraft_settings
    config = settings(dict(aircraft=[name], altitude_m=float(altitude), throttle=throttle / 100., afterburner=throttle > 100.,
                           speed_max_kmh=float(min(4000., max(300., math.ceil(top_kmh / 10.) * 10. + 50.))), **json.loads(mass)))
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
    try:curve = level_curve(name, altitude, throttle, pitch, mass, (0., 4000.))
    except ValueError:curve = []
    top = best = None
    if curve:
        climbing = [i for i, r in enumerate(curve) if r['ps_mps'] >= 0.]
        if climbing:
            i = climbing[-1]
            if i + 1 < len(curve):
                a, b = curve[i], curve[i + 1]
                top = a['speed_kmh'] + (b['speed_kmh'] - a['speed_kmh']) * a['ps_mps'] / (a['ps_mps'] - b['ps_mps'])
                rows.append(figure('Top speed', top, 'km/h TAS'))
            else:
                top = curve[i]['speed_kmh']
                rows.append(figure('Top speed', top, 'km/h TAS', note='speed limit'))
            best = max(curve, key=lambda r: min(r['ps_mps'], r['speed_kmh'] / 3.6))
            rows.append(figure('Best climb rate', min(best['ps_mps'], best['speed_kmh'] / 3.6), 'm/s', 1, note=f"at {best['ias_kmh']:,.0f} km/h IAS"))
    try:
        with lock:turn, overload = sustained_turn(name, altitude, throttle, mass, top or 1300.)
    except (ValueError, KeyError, IndexError):turn = overload = None
    if turn:rows.append(figure('Best sustained turn', turn[0], '°/s', 1, note=f'at {turn[1]:,.0f} km/h TAS'))
    if curve:
        # Flaps up and fully down whatever the flap setting: the curve above where it is that setting, else a short sweep.
        selected, stall = float(json.loads(mass).get('flaps_percent', 0.)), []
        for flaps in (0., 100.) if has_flaps else (0.,):
            if flaps == selected:
                stall.append(curve[0]['ias_kmh'])
                continue
            try:other = level_curve(name, altitude, throttle, pitch, json.dumps(dict(json.loads(mass), flaps_percent=flaps), sort_keys=True),
                                    (0., math.ceil(curve[0]['speed_kmh'] * 1.3 + 30.)))
            except ValueError:other = []
            stall.append(other[0]['ias_kmh'] if other else None)
        rows.append(figure('Stall speed · clean / full flaps', stall, 'km/h IAS'))
    return section('PERFORMANCE', rows), best, overload


GEAR_SCAN_M = 1000     # altitude step of the search for supercharger gear changes
GEAR_EXACT_M = 10      # a gear change is placed within this many metres
GEAR_TOP_M = 15000


def gear_changes(name, throttle, pitch, mass, ias_kmh):
    """[(gear number, altitude in m where it takes over)] along a climb at this IAS and throttle: the engine page's
    engine state (nose on the flight path, automatic gear selection) at whole metres and whole km/h of true airspeed.
    Only shifts up to a gear not used below are listed (far above its last gear's height the selection can fall back
    to a lower gear, the Fw 190 A-5 near 12.5 km: no shift a pilot makes)."""
    from engine_performance import point
    def gears(height):
        tas = round(ias_kmh / ias_factor(float(height)))
        try:row = point(name, float(height), float(tas), float(throttle), pitch, None, 'speed', False, mass)
        except ValueError:return None
        return tuple(row['gear']) if row and row.get('solved') and row.get('gear') else None
    out, low, state = [], 0, gears(0)
    if state is None:return out
    first = state
    for height in range(GEAR_SCAN_M, GEAR_TOP_M + 1, GEAR_SCAN_M):
        above = gears(height)
        if above is None:break
        if above != state:
            a, b = low, height
            while b - a > GEAR_EXACT_M:
                middle = (a + b) // 2
                here = gears(middle)
                if here is None:break
                if here == state:a = middle
                else:b = middle
            if max(above) > max([g for g, _ in out], default=max(first)):out.append((max(above), float(b)))
        low, state = height, above
    return out


def propulsion_figures(chart, entry, name, throttle, pitch, mass, best):
    """Power or thrust and its ratio to weight in the best-climb state, and the supercharger gear changes of that climb."""
    if best is None:return section('PROPULSION AT BEST CLIMB SPEED', [])
    total, rows = float(chart.mass['mass']), []
    power, thrust = best.get('power_hp'), best.get('thrust_kgf')
    # Thrust for every aircraft (propeller thrust for props), so jets and props compare on one row.
    if thrust is not None:rows += [figure('Thrust', thrust, 'kgf'), figure('Thrust / weight', thrust / total, '', 2)]
    if entry['propulsion'] in PROPS and power:
        rows += [figure('Power', power, 'hp'), figure('Power / weight', power / total, 'hp/kg', 3)]
        from jet_catalog import engines
        staged = any(int(scalar(e.get('Compressor', {}).get('NumSteps'), 1)) > 1 for _, e in engines(chart.fm))
        try:changes = gear_changes(name, throttle, pitch, mass, best['ias_kmh']) if staged else []
        except (ValueError, KeyError, IndexError):changes = []
        for gear, height in changes:rows.append(figure(f'Supercharger gear {gear} from', height, 'm'))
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
    propulsion = propulsion_figures(chart, entry, name, throttle, pitch, mass, best)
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
                    radiators=radiators(name), elapsed_s=time.perf_counter() - started)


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
