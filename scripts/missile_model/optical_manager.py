"""Recovered optical flight-manager orchestration, client 2.59.0.34.

143ebb860: the primary path with no aircraft/provider object, and the provider
path of an inertial missile (projected inertial point as the seeker's 'ins'
designation, flight inertial update, datalink indicator). Seeker, inertial and
three controller services are explicit callbacks; this module does not
integrate their independently recovered histories.
"""
from copy import deepcopy
import math
from kernels import f32,add,sub,mul,safe_div
from flight_inertial import body_direction
from radar_handoff import manager_inertial
from radar_provider_manager import designation_indicator


def leading_angles(angles,rate,q,gain):
    """Native 143ebc42e..598 expression order, including nonunit q behavior."""
    x,y,z,w=map(f32,q);rx,ry,rz=map(f32,rate)
    xz=mul(x,z);yw=mul(y,w);tworx=add(rx,rx)
    first=mul(add(yw,xz),tworx)
    yz2=mul(add(y,y),z);minus2wx=mul(mul(-2.,w),x)
    first=add(mul(add(minus2wx,yz2),ry),first)
    zz2=add(mul(z,z),mul(z,z));zw=mul(z,w)
    wwminus1=add(add(mul(w,w),mul(w,w)),-1.)
    first=add(mul(add(zz2,wwminus1),rz),first)
    second=mul(sub(zw,mul(x,y)),tworx)
    second=sub(second,mul(add(add(mul(y,y),mul(y,y)),wwminus1),ry))
    second=add(mul(sub(minus2wx,yz2),rz),second)
    return [add(mul(second,gain),angles[0]),sub(angles[1],mul(first,gain))]


def update(p,state,old,new,elapsed,services,*,suppress=False,context_value=0.,provider=None,records=(),
           channel_counts=(0,0),seeker_rate=None):
    """Run manager decisions around supplied seeker/controller results.

All frames are native 14-float body states: position, xyzw quaternion, velocity,
angular velocity, timestamp. Callback arguments and results are plain dicts.
State includes mutable manager outputs plus the seeker fields copied to them.
provider is None or the available/pose/velocity callback mapping of the
launching aircraft; records is its ordered designation list. With a present
provider, inertial navigation and a valid inertial point, the manager projects
that point for the seeker, advances it after the seeker (services project and
inertial_update, arguments as flight_inertial) and guides on it between locks.
seeker_rate is the seeker's stored angular rate, read only by an inactive
manager that still advances its inertial point.
No source/provider object or designation record is silently synthesized.
"""
    notify=p.get('designation_notification',False)
    if notify and 'datalink_limit' not in p:raise NotImplementedError('Designation notification remains separate')
    s=deepcopy(state);events=[];elapsed=f32(elapsed)
    old=list(map(f32,old));new=list(map(f32,new));dt=sub(new[13],old[13]);tracking=False
    def call(name,args):
        events.append(dict(service=name,arguments=deepcopy(args)))
        return services[name](deepcopy(args))
    def aircraft(name):
        events.append(dict(service='provider_'+name,arguments={}))
        return provider[name]()
    def estimate(use_seeker,direction,stored_rate,angles,rate):
        position=list(map(f32,aircraft('pose')['position']))
        quaternion=list(map(f32,aircraft('pose')['quaternion']))
        velocity=list(map(f32,aircraft('velocity')))
        estimated=call('inertial_update',dict(state=manager_inertial(s),
            view=dict(records=list(records),point=position,quaternion=quaternion,velocity=velocity),
            origin=new[:3],quaternion=new[3:7],velocity=new[7:10],use_seeker=use_seeker,
            direction=direction,angular_rate=stored_rate,range_valid=False,
            distance=0.,radial_speed=0.,designation_valid=False,
            designation_point=[0.,0.,0.],designation_velocity=[0.,0.,0.],
            channel_first=channel_counts[0],channel_last=channel_counts[1],source_mask=p['designation_mask'],
            time=new[13],dt=dt,angles=angles,rate=rate))
        for key,value in estimated['state'].items():s['inertial_'+key]=deepcopy(value)
        return estimated['angles'][:],estimated['rate'][:]
    available=provider is not None and bool(aircraft('available'))
    if not s['active']:
        if available and p['inertial_navigation'] and s['inertial_valid']:
            if seeker_rate is None:raise NotImplementedError('Inactive inertial manager update needs the seeker rate')
            angles,rate=estimate(False,s['seeker_direction'],list(seeker_rate),[0.,0.],[0.,0.,0.])
            if p['leading_gain']>0. and elapsed<add(p['leading_times'][0],p['leading_times'][1]):
                angles=leading_angles(angles,rate,new[3:7],p['leading_gain'])
            orientation=call('orientation',dict(time=elapsed,range_squared=0.,quaternion=new[3:7],omega=new[10:13],
                angles=angles,context_value=f32(context_value),dt=dt,fins=s['fins'],auxiliary=s['orientation_auxiliary']))
            s['orientation_auxiliary']=orientation['auxiliary']
        s.update(strength=0.,fins=[0.,0.],count=0,auxiliary_flag=False)
    else:
        mode=s['mode']
        # Native unsigned comparison: negative enum values do not enter 0/1.
        if (mode&0xffffffff)<2:
            begin=elapsed>p['lock_timeout']
            if p['inertial_navigation'] and s['inertial_valid']:
                d=[sub(add(a,b),c) for a,b,c in zip(s['inertial_offset'],s['inertial_point'],new[:3])]
                distance=add(add(mul(d[2],d[2]),mul(d[1],d[1])),mul(d[0],d[0]))
                terms=[mul(a,b) for a,b in zip(d,s['seeker_direction'])]
                projection=add(terms[2],add(terms[1],terms[0]))
                begin=begin and mul(abs(projection),projection)>mul(p['lock_cone_threshold'],distance) and distance<mul(p['lock_distance'],p['lock_distance'])
            if begin:s.update(mode=3,transition_time=new[13])
        elif mode==5 and sub(new[13],math.trunc(new[13]))<sub(old[13],math.trunc(old[13])):
            s.update(mode=3,transition_time=new[13])
        inertial=provider is not None and bool(aircraft('available')) and bool(p['inertial_navigation']) and bool(s['inertial_valid'])
        mode=s['mode'];seeker_mode=(6,6,6,7,8,6)[mode] if 0<=mode<=5 else 0
        request=dict(mode=seeker_mode,old=old[:10]+[old[13]],new=new[:10]+[new[13]],
            flag=s['seeker_flag'],suppress=bool(suppress),transition_time=s['transition_time'],scan_phase=s['scan_phase'])
        range_squared=0.;time_to_hit=0.;closure=0.
        if inertial:
            # The missile is its own provider here: a monostatic projection.
            projected=call('project',dict(state=manager_inertial(s),origin=new[:3],velocity=new[7:10],
                provider_origin=new[:3],provider_velocity=new[7:10],rate_limit=p['rate_max']))
            request['designation']=dict(source=4 if projected['valid'] else 255,
                direction=body_direction(new[3:7],projected['direction']),
                angular_rate=body_direction(new[3:7],projected['angular_rate']))
            range_squared=mul(projected['range'],projected['range']);closure=projected['closure']
            time_to_hit=safe_div(projected['range'],closure)
        observation=call('seeker',request)
        s.update(scan_phase=observation['scan_phase'],seeker_direction=observation['direction'],
            seeker_distance=observation['distance'],seeker_point_valid=observation['point_valid'])
        tracking=observation['tracking'];angles=list(observation['angles'])
        if inertial:
            angles,rate=estimate(tracking,observation['direction'],observation['state_angular_rate'],
                angles,observation['angular_rate'])
            # A lock gained or lost this tick clears the rate handed to guidance.
            if tracking!=s['tracking']:rate=[0.,0.,0.]
        else:rate=observation['angular_rate'] if tracking else [0.,0.,0.]
        if p['leading_gain']>0. and elapsed<add(p['leading_times'][0],p['leading_times'][1]):
            angles=leading_angles(angles,rate,new[3:7],p['leading_gain'])
        orientation=call('orientation',dict(time=elapsed,range_squared=range_squared,quaternion=new[3:7],omega=new[10:13],
            angles=angles,context_value=f32(context_value),dt=dt,fins=s['fins'],auxiliary=s['orientation_auxiliary']))
        s.update(fins=orientation['fins'],orientation_auxiliary=orientation['auxiliary'])
        if not orientation['override']:
            if tracking or p['inertial_navigation']:
                feedback=[mul(sub(a,b),safe_div(1.,dt)) for a,b in zip(new[7:10],old[7:10])]
                guidance=call('guidance',dict(time=elapsed,time_to_hit=time_to_hit,range_squared=range_squared,position=new[:3],
                    quaternion=new[3:7],velocity=new[7:10],feedback=feedback,direction=s['seeker_direction'],
                    angular_rate=rate,navigation=new[7:10],dt=dt,fins=s['fins']))
                s['fins']=guidance['fins']
                propulsion=call('propulsion',dict(time=elapsed,position=new[:3],velocity=new[7:10],
                    time_to_hit=time_to_hit,closure=closure,dt=dt,factors=s['factors']))
                s['factors']=propulsion['factors']
            else:s['fins']=[0.,0.]
        s.update(strength=observation['strength'],count=observation['count'],
            auxiliary_flag=p['auxiliary_flag'],auxiliary=observation['auxiliary'])
    if tracking or (s['mode']!=0 and not p['reacquire']):s['mode']=4
    elif s['mode']==4:s.update(mode=3,transition_time=new[13])
    elif s['mode']==3 and not p['scan_half_sector']>p['half_fov']:s['mode']=5
    s.update(engaged=s['mode']>=3,tracking=tracking,direction=s['seeker_direction'][:],
        distance=s['seeker_distance'],point_valid=s['seeker_point_valid'])
    if notify:s['designation_indicator']=designation_indicator(p,s['inertial_source_tag'],records,channel_counts)
    return dict(state=s,events=events)
