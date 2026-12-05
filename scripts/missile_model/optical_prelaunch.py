"""Independent optical launcher for pinned client 2.59.0.34.

Cold activation, warm-up, acquisition/tracking with supplied designation
records, lock-after-launch readiness with its prediction preview, launcher
inertial history, availability gate and constructor handoff (launcher update
143eb9100, handoff 143eba430). Uses the explicit geometric_optical_v1 policy.
Aircraft command scheduling, permanent activation, designation-required,
extra-difficulty and dual-head paths are excluded.
All state is JSON serializable; update never mutates caller-owned histories.
"""
from copy import deepcopy
import math
import struct
from kernels import f32, add, sub, mul, div, safe_div
from optical_modes import update as seeker_update
from geometric_optical_observation import observe
from launcher_designation import select
from launcher_inertial import initial as inertial_initial, update as inertial_update
from radar_activation import world_to_body
from radar_provider_properties import inertial_properties


def lock_mode(config):
    """Loader 143eb7310: legacy lockAfterLaunch is only the default string.

    0 lock before launch, 1 lock after launch, 2 either. An explicit lockMode
    replaces the default; an unrecognized string selects lock before launch.
    """
    mode = config.get('lockMode', 'LOAL' if config.get('lockAfterLaunch', False) else 'LOBL')
    return 0 if mode == 'LOBL' else 1 if mode == 'LOAL' else 2 if mode == 'LOAL+LOBL' else 0


def properties(rocket, guidance):
    """Combine authored launcher fields with the exported seeker properties."""
    if rocket.get('guidanceType') != 'optical':
        raise ValueError('Optical rocket required')
    config = rocket['guidance']
    unsupported = ('permanentlyActivated', 'applyExtraDifficultyParameters', 'opticalSeeker2')
    if any(config.get(key) for key in unsupported):
        raise NotImplementedError('Single-head launcher without permanent activation required')
    if config['opticalSeeker'].get('designationRequired', False):
        raise NotImplementedError('Designation-required launcher is unsupported')
    work = f32(config.get('workTime', struct.unpack('<f', struct.pack('<I', 0x4efffeab))[0]))
    inertial = inertial_properties(config)
    manager = guidance['manager']
    return dict(warm_up=f32(config.get('warmUpTime', 0.)), work_time=work,
                acquisition_time=f32(config.get('acquisitionTime', work)),
                uncage=bool(config.get('uncageBeforeLaunch', False)),
                seeker=deepcopy(guidance['seeker']), observation=deepcopy(guidance['observation']),
                los_check_timeout=f32(guidance['los_check_timeout']),
                lock_mode=lock_mode(config), inertial=bool(manager['inertial_navigation']),
                inertial_mandatory=bool(config.get('inertialNavigationMandatory', False)),
                lock_timeout=f32(manager['lock_timeout']), lock_distance=f32(manager['lock_distance']),
                speed_up=f32(config.get('afterLaunchSpeedUp', 0.)),
                prediction_coefficient=f32(guidance['observation']['sine']),
                inertial_drift_speed=inertial['drift_speed'], inertial_no_drift=bool(inertial['gnss']))


def initial():
    """Recovered launcher constructor state, before any reset or activation."""
    raw = [0]*32
    raw[16:20] = raw[28:32] = [255]*4
    seeker = dict(angles=[0., 0.], direction=[1., 0., 0.], angular_rate=[0., 0., 0.],
                  widths=[0., 0.], gap=0., distance=-1., los_check_time=0., los_cache_valid=False)
    return dict(phase=0, activation_time=-float.fromhex('0x1.fffffep127'), output_phase=-1,
                seeker=dict(state=seeker, opaque_state=raw), strength=0.,
                association_flag=False, inertial=inertial_initial())


def activate(state, time):
    """Invoke the recovered cold activation command at supplied absolute time."""
    if state['phase'] != 0:
        raise ValueError('Activation requires phase 0; command toggling is unsupported')
    if not math.isfinite(time):
        raise ValueError('Finite activation time required')
    out = deepcopy(state)
    out.update(phase=0x20, activation_time=f32(time))
    return out


def ready_phase(mode):
    """Phase entered when warm-up ends: acquisition, either-mode acquisition or ready."""
    return 0x31 if mode == 2 else 0x50 if mode == 1 else 0x30


def body_frame(body):
    return dict(position=list(map(f32, body[:3])), quaternion=list(map(f32, body[3:7])),
                velocity=list(map(f32, body[7:10])), time=f32(body[13]))


def prediction_shift(p, old, designation, inertial_valid):
    """Position shift of the lock-after-launch preview, native 143eb9c67..a34d.

    The launcher looks from where the missile would be when its seeker opens:
    old velocity plus half the authored speed-up along body +X, over the lock
    time-out. With a valid inertial point it instead looks from the range at
    which the seeker can begin its search, and reports no preview at all while
    that range lies beyond the authored lock distance.
    """
    x, y, z, w = map(f32, old[3:7])
    fz = sub(mul(x, z), mul(w, y)); fz = add(fz, fz)
    fy = add(mul(z, w), mul(y, x)); fy = add(fy, fy)
    fx = add(mul(w, w), mul(x, x)); fx = add(add(fx, fx), -1.)
    length = f32(math.sqrt(add(add(mul(fz, fz), mul(fy, fy)), mul(fx, fx))))
    inverse = div(1., length) if length > f32(4e-19) else 0.
    factor = mul(mul(.5, p['speed_up']), inverse)
    timeout = p['lock_timeout']
    shift = [mul(add(mul(factor, fx), old[7]), timeout),
             mul(add(mul(fy, factor), old[8]), timeout),
             mul(add(mul(fz, factor), old[9]), timeout)]
    result = dict(position_offset=shift, early_return=False)
    if not (p['inertial'] and inertial_valid):
        return result
    d = designation
    closure = add(-d['radial_velocity'] if d['range_valid'] else
                  d['closure'] if d['closure_valid'] else 0., p['speed_up'])
    drift = 0. if p['inertial_no_drift'] else mul(p['inertial_drift_speed'], f32(.18260720372200012))
    coefficient = p['prediction_coefficient']
    denominator = add(mul(closure, coefficient), drift)
    travel = mul(safe_div(mul(coefficient, d['range']), denominator), closure)
    cutoff = sub(d['range'], p['lock_distance'])
    result.update(travel=travel, cutoff=cutoff)
    if travel < cutoff:
        result['early_return'] = True
        return result
    candidate = add(d['range'], mul(closure, -3.))
    # minss keeps its second operand unless the first is strictly smaller.
    candidate = candidate if candidate < travel else travel
    dx, dy, dz = d['direction']
    cz, cy, cx = mul(dz, candidate), mul(dy, candidate), mul(candidate, dx)
    ahead = add(add(mul(cz, dz), mul(cy, dy)), mul(cx, dx))
    current = add(add(mul(dz, shift[2]), mul(dy, shift[1])), mul(dx, shift[0]))
    if ahead > current:
        result['position_offset'] = [cx, cy, cz]
    return result


def update(p, state, old, new, targets, *, available=True, records=(), lag_limit=.2,
           associated_flag=None, suppress=False):
    """Advance with supplied 14-float launcher body records (position/q/v/w/time).

    records is the aircraft's ordered designation list (launcher_designation
    record fields); an empty list is the no-designation case. Normal launcher
    context flags. Availability false preserves histories and clears only the
    output phase. Timers use binary32 subtraction and strict greater-than.
    associated_flag(id) resolves the optional native unit eligibility flag; its
    absence is rejected if a designation carries a real unit ID.
    """
    if state['phase'] not in (0, 0x20, 0x30, 0x31, 0x40, 0x50):
        raise ValueError('Unsupported launcher phase')
    if len(old) != 14 or len(new) != 14 or not all(math.isfinite(x) for x in [*old, *new]):
        raise ValueError('Finite 14-float body records required')
    old_time, new_time = f32(old[13]), f32(new[13])
    if new_time < old_time:
        raise ValueError('Launcher time must not run backwards')
    out = deepcopy(state)
    result = dict(state=out, mode=None, phase_at_seeker=None, seeker_output=None, observations=[],
                  selection=None, modes=[], prediction=None)
    if not available:
        out['output_phase'] = 0
        return result
    mode_setting = p['lock_mode']
    mask = p['seeker']['designation_mask']
    selection = select(body_frame(new), list(records), mask, mask, lag_limit=lag_limit)
    d = selection['output']
    result['selection'] = selection
    out['association_flag'] = False
    if d['target_id'] != -1:
        if associated_flag is None:
            raise NotImplementedError('Associated-unit eligibility service required')
        out['association_flag'] = bool(associated_flag(d['target_id']))
    q = list(map(f32, new[3:7]))
    designation = dict(source=d['source'], direction=world_to_body(q, d['direction']),
                       angular_rate=world_to_body(q, d['angular_rate']))
    phase = out['phase']
    ss = out['seeker']
    if p['inertial']:
        # The call at 143eb994a passes the seeker direction for both vector arguments.
        direction = ss['state']['direction']
        out['inertial'] = inertial_update(out['inertial'], new[:3], new[7:10], direction, direction,
            use_seeker=phase == 0x40 and p['uncage'], range_valid=False, distance=0., radial_velocity=0.,
            designation_valid=bool((mask >> (d['source'] & 31)) & 1) and d['range_valid'],
            designation_point=d['point'], designation_velocity=d['velocity'], source_tag=d['source_tag'])
    age = sub(new_time, out['activation_time'])
    if phase == 0x20 and age > p['warm_up']:
        phase = ready_phase(mode_setting)
        out['activation_time'] = new_time
    elif phase == 0x30 and age > p['acquisition_time']:
        phase = 0
    elif phase == 0x31 and age > p['acquisition_time']:
        phase = 0x50
    elif phase > 0x31 and age > p['work_time']:
        phase = 0
    elif (phase > 0 and mode_setting == 1 and p['inertial'] and p['inertial_mandatory']
          and not out['inertial']['valid']):
        phase = 0
    out['phase'] = phase

    def seek(mode, old_position, new_position, keep_strength=True):
        raw = ss['opaque_state']

        def observation(temporary):
            os = dict(temporary, reject_time=struct.unpack('<f', bytes(raw[24:28]))[0],
                      target_id=struct.unpack('<i', bytes(raw[28:32]))[0])
            measured = observe(p['observation'], os, q, new_position, targets,
                               dt=sub(new_time, old_time), new_time=new_time, collect=mode in (5, 8))
            result['observations'].append(measured)
            changed = raw[:]
            changed[24:28] = struct.pack('<f', measured['state']['reject_time'])
            changed[28:32] = struct.pack('<i', measured['state']['target_id'])
            if measured['accepted']:
                changed[0] = 0
            return dict(available=measured['accepted'], measurement=measured['measurement'],
                        distance=measured['state']['distance'], strength=measured['strength'],
                        flag=measured['flag'], count=measured['reported_target_count'],
                        auxiliary=measured['auxiliary'], opaque_state=changed,
                        refresh_los_cache=not temporary['los_cache_valid'] and measured['state']['los_cache_valid'])

        child = seeker_update(p['seeker'], ss['state'], q, old_time, new_time, observation,
                              mode=mode, opaque_state=raw, designation=designation, suppress=suppress,
                              los_check_timeout=p['los_check_timeout'])
        ss['state'] = child['state']
        ss['opaque_state'] = child['opaque_state']
        if keep_strength:
            out['strength'] = child['outputs']['strength']
        result['modes'].append(mode)
        result.update(mode=mode, seeker_output={key: child['outputs'][key] for key in
                                                ('tracking', 'strength', 'flag', 'count', 'auxiliary')})
        return child['outputs']['tracking']

    here = list(map(f32, new[:3]))
    before = list(map(f32, old[:3]))
    preview = phase == 0x50
    result['phase_at_seeker'] = phase
    if phase == 0x31:
        if seek(4, before, here):
            phase = out['phase'] = 0x40
        else:
            preview = True
    if preview:
        predicted = prediction_shift(p, old, d, out['inertial']['valid'])
        result['prediction'] = predicted
        if predicted['early_return']:
            out['strength'] = 0.
            out['output_phase'] = phase
            return result
        shift = predicted['position_offset']
        seek(3, [add(a, b) for a, b in zip(before, shift)], [add(b, a) for a, b in zip(here, shift)])
        seek(2, before, here, keep_strength=False)
    else:
        mode = 4 if phase == 0x30 else 4 | int(p['uncage']) if phase == 0x40 else 0
        tracking = seek(mode, before, here)
        if phase == 0x30 and tracking:
            phase = 0x40
        elif phase == 0x40 and not tracking:
            phase = 0x31 if mode_setting == 2 else 0x30
        out['phase'] = phase
    if phase == 0x31:
        published = 0x50
        if p['inertial'] and p['inertial_mandatory']:
            published = 0x50 if out['inertial']['valid'] else 0x30
    else:
        published = phase
    out['output_phase'] = published
    return result


def handoff_mode(phase, mode_setting):
    """Flight-manager mode chosen by constructor 143eba430 from the launcher."""
    if mode_setting == 1:
        return 0
    if mode_setting != 2:
        return 4
    return 4 if phase == 0x40 else 0


def constructed_guidance(state, template, *, lock_mode=0, inertial=False):
    """Transfer launcher history into a supplied cold flight-constructor template.

    143eba687..6b7 copies 80 bytes (+0c..+5b of the seeker), then resets the
    integer at +4c and byte at +50. Visibility cache is newly initialized.
    Controller construction and supplied active status remain in the template.
    The constructor also copies the launcher's 44 inertial bytes and its
    association byte; those are represented only for an inertial launcher,
    whose flight manager reads them. Call normal release initialization
    afterwards to apply launch spread, tags and controller initialization.
    """
    out = deepcopy(template)
    ss = deepcopy(state['seeker'])
    ss['state'].update(los_check_time=0., los_cache_valid=False)
    ss['opaque_state'][16:20] = [255]*4
    ss['opaque_state'][20] = 0
    out['seeker'] = ss
    out['manager'].update(mode=handoff_mode(state['phase'], lock_mode), seeker_direction=ss['state']['direction'][:],
                          seeker_distance=ss['state']['distance'],
                          seeker_point_valid=bool(ss['opaque_state'][0]))
    if inertial:
        for key, value in state['inertial'].items():
            out['manager']['inertial_' + key] = deepcopy(value)
        out['manager']['association_flag'] = bool(state['association_flag'])
    return out
