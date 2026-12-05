"""Ideal aircraft support for the website's recovered flight compositions.

Aircraft motion and perfect sensor pointing are scenario assumptions. The
provider manager, inertial estimate, seeker and controls remain recovered code.
Radar missiles always fly with support; an optical missile does when its
loaded manager has inertial navigation, the only path that reads the aircraft.
"""
from copy import deepcopy

from flight_session import digest
from geometric_radar import update as geometric_seeker, BOUND
from kernels import f32, sub
from optical_point_flight import update as flight_update
from radar_provider_controls import update as provider_controls
from radar_provider_properties import extend, inertial_properties, same, flag
from optical_provider_controls import update as optical_provider_controls
from geometric_optical_observation import observe as optical_observe
from missile_initialization import radar_properties


def optical_support(properties):
    """Whether this optical missile's flight manager reads the launching aircraft."""
    return bool(properties['guidance']['manager']['inertial_navigation'])


def optical_profile_with_support(profile):
    """Add the provider manager's loaded fields to an inertial optical profile.

    The seeker's rate limit and designation mask and the inertial block are
    read where the property loader stores them; nothing is tuned here. Other
    optical profiles are returned as they are.
    """
    if not optical_support(profile['properties']):
        return profile
    out = deepcopy(profile)
    p = out['properties']
    guidance = p['guidance']
    inertial = inertial_properties(p['rocket']['guidance'])
    manager = guidance['manager']
    same(flag(manager['designation_notification'], 'designation_notification'), inertial['datalink'], 'parent+1e1 datalink')
    extra = dict(rate_max=guidance['seeker']['shared']['rate_max'], designation_mask=guidance['seeker']['designation_mask'],
                 datalink_reconnect=inertial['reconnect'], datalink_limit=inertial['channels_max'],
                 datalink_counter=inertial['keep_channels_for_last'])
    for key, value in extra.items():
        if key in manager:
            same(manager[key], value, 'existing manager.' + key)
        manager[key] = value
    if 'inertial' in guidance:
        same(guidance['inertial'], inertial, 'existing expanded inertial properties')
    guidance['inertial'] = inertial
    out['properties_sha256'] = digest(p)
    return out


def profile_with_support(profile):
    """Validate provider fields using the saved native channel, retaining policy."""
    from pathlib import Path
    if profile.get('family') == 'optical':
        return optical_profile_with_support(profile)
    out = deepcopy(profile)
    p = out['properties']
    launcher = radar_properties()[Path(out['asset']).name]
    ordinary = deepcopy(p['guidance'])
    # Exported launch profiles already contain the geometric distance override.
    # The provider loader checks ordinary channel semantics. Supply its saved
    # native mode channel for that check, then retain the original policy seeker.
    ordinary['seeker']['modes']['distance'] = deepcopy(launcher['modes']['distance'])
    expanded = extend(p['rocket'], ordinary, launcher_properties=launcher)
    expanded['seeker'] = p['guidance']['seeker']
    p['guidance'] = expanded
    out['properties_sha256'] = digest(p)
    return out


def ideal_context(launch, target, time, source_mask):
    """A present source at prescribed pose, with one current designation record.

    Support follows the launch position/velocity with constant attitude. Records
    are stamped at the current tick; relative velocity is relative to that source.
    Authored datalink eligibility still belongs to the native helper. There is no
    channel contention, clutter, signature loss or support outage in this policy.
    """
    origin = [f32(a+v*time) for a,v in zip(launch['position'],launch['velocity'])]
    velocity = list(map(f32,launch['velocity']))
    pose = dict(position=origin, quaternion=launch['quaternion'][:])
    source = next((s for s in (6,3,5,2,1,4,7,8,9,0) if source_mask & (1<<s)), None)
    records = [] if source is None else [dict(source=source, source_tag=0, target_id=-1, time=f32(time),
        origin_override=False, point_valid=True, velocity_valid=True, flag48=True, priority=True,
        origin=origin[:], point=target['position'][:], direction=[0.,0.,0.],
        relative_velocity=[sub(a,b) for a,b in zip(target['velocity'],velocity)])]
    return dict(provider=dict(available=lambda:True, pose=lambda:deepcopy(pose), velocity=lambda:velocity[:]),
                records=records, channel_counts=(0,0), lag_limit=f32(.2),
                source_direction=lambda kind,t,direction: list(direction), observation_range=True)


def supported_radar_step(launch, *, immutable_properties=False):
    """Return the transient step callback carried through frame/interaction copies."""
    launch = deepcopy(launch)
    prepared_source = None
    prepared_guidance = None

    def step(p, state, targets, dt):
        nonlocal prepared_source, prepared_guidance
        if p.get('policy') != 'geometric_radar_v1' or len(targets) != 1:
            raise ValueError('Ideal radar support requires one geometric-policy target')
        if not immutable_properties or prepared_source is not p['guidance']:
            guidance_properties = deepcopy(p['guidance'])
            # Inertial projection reaches the designation helper during coast
            # modes. Only these fixed policy parameters are prepared here.
            designation = guidance_properties['seeker']['modes']['designation']
            for name in ('distance','doppler'):
                axis = designation[name]
                axis.update(minimum=0. if name=='distance' else -BOUND, maximum=BOUND,
                            unambiguous=2*BOUND, signal_width_min=max(1.,axis['signal_width_min']))
            if immutable_properties:
                prepared_source, prepared_guidance = p['guidance'], guidance_properties
        else:
            guidance_properties = prepared_guidance

        def guidance(unused, history, old, new, elapsed, clocks, points, **kwargs):
            context = ideal_context(launch, points[0]['scene']['new_target'], new[13],
                                    guidance_properties['manager']['designation_mask'])
            return provider_controls(guidance_properties,history,old,new,elapsed,clocks,points,None,context,
                                     seeker_step=geometric_seeker,**kwargs)
        return flight_update(p,state,targets,dt,guidance_step=guidance)
    return step


def supported_optical_step(launch):
    """Flight step of an inertial optical missile with the ideal aircraft support.

    Each point target carries its velocity as well as its position, for the
    aircraft's designation record. The seeker keeps the geometric optical policy.
    """
    launch = deepcopy(launch)

    def step(p, state, targets, dt):
        if len(targets) != 1 or 'velocity' not in targets[0]:
            raise ValueError('Ideal optical support requires one point target with its velocity')

        def guidance(properties, history, old, new, elapsed, clocks, points, **kwargs):
            context = ideal_context(launch, points[0], new[13], properties['manager']['designation_mask'])
            return optical_provider_controls(properties,history,old,new,elapsed,clocks,points,context,
                                             observation_step=optical_observe,**kwargs)
        return flight_update(p,state,targets,dt,guidance_step=guidance)
    return step


def supported_step(flight, launch, *, immutable_properties=False):
    """The flight step that carries aircraft support for this session, or None."""
    if flight.family == 'radar':
        return supported_radar_step(launch, immutable_properties=immutable_properties)
    if flight.family == 'optical' and optical_support(flight.properties):
        return supported_optical_step(launch)
    return None
