#pragma once
#include "radar_tracking.h"
#include "radar_support_math.h"
namespace wt_sensor {
struct RadarBodyFrame {float position[3],quaternion[4],velocity[3],time;};
static_assert(sizeof(RadarBodyFrame)==44,"Current seeker frame");
struct RadarDesignation {
    unsigned char present,reserved[3];float direction[3],angular_rate[3];
    unsigned char range_valid,reserved1d[3];float range;
    unsigned char closure_valid,reserved25[3];float closure;int target_id;
};
static_assert(sizeof(RadarDesignation)==0x30,"Current designation prefix");
struct RadarDesignationProperties {RadarTrackingProperties tracking;float doppler_to_distance;unsigned char use_target_id;};
// 1441552d0..1441553fd. The caller owns whether designation is present; this
// helper does not check its presence byte. Absent scalar channels are untouched.
inline bool radar_activate_designation(const RadarDesignationProperties& p,RadarTrackingState& state,
                                      const RadarBodyFrame& frame,const RadarDesignation& designation){
    RadarTrackingState next=state;
    shared_designate(p.tracking.shared,frame.quaternion,designation.direction,designation.angular_rate,next.shared,true);
    next.channel=0;
    if(designation.range_valid==1 && p.tracking.distance.present==1){
        float value=p.doppler_to_distance*designation.closure+designation.range;
        if(!radar_fmod(value,p.tracking.distance.unambiguous,value))return false;
        next.range_valid=1;next.range=radar_axis_clamp(value,p.tracking.distance);next.range_rate=0.f;
    }
    if(designation.closure_valid==1 && p.tracking.doppler.present==1){
        float value;
        if(!radar_fmod(designation.closure,p.tracking.doppler.unambiguous,value))return false;
        next.closure_valid=1;next.closure=radar_axis_clamp(value,p.tracking.doppler);next.closure_rate=0.f;
    }
    if(p.use_target_id==1 && designation.target_id!=-1)next.associated_id=designation.target_id;
    state=next;return true;
}
// 144155400..1441557d0. Returns the actual combined angular/scalar admission.
// A math dependency is separate from a native rejection and publishes nothing.
inline RadarTrackingResult radar_apply_designation(const RadarDesignationProperties& p,RadarTrackingState& state,
        const RadarBodyFrame& frame,const RadarDesignation& designation,float dt){
    RadarTrackingState next=state;
    bool accepted=shared_designate(p.tracking.shared,frame.quaternion,designation.direction,designation.angular_rate,next.shared,false);
    next.channel=0;float inverse=magnitude(dt)>4.e-19f?1.f/dt:0.f;
    if(designation.range_valid==1){
        const auto& axis=p.tracking.distance;float value=designation.range;
        next.range_valid=1;
        if(axis.present==1){
            float wrapped;
            if(!radar_fmod(p.doppler_to_distance*designation.closure+value,axis.unambiguous,wrapped))return RadarTrackingResult::math_dependency;
            value=radar_axis_clamp(wrapped,axis);
            accepted=accepted && magnitude(wrapped-value)<.5f*axis.signal_width_min;
        }
        float change=value-next.range;next.range=value;
        float world[3];designation_world(frame.quaternion,designation.direction,world);
        float x=world[0]*frame.velocity[0],y=world[1]*frame.velocity[1],z=world[2]*frame.velocity[2];
        next.range_rate=(z+change*inverse)+(y+x);
    }
    if(designation.closure_valid==1){
        const auto& axis=p.tracking.doppler;float value=designation.closure;
        next.closure_valid=1;
        if(axis.present==1){
            float wrapped;if(!radar_fmod(value,axis.unambiguous,wrapped))return RadarTrackingResult::math_dependency;
            value=radar_axis_clamp(wrapped,axis);
            accepted=accepted && magnitude(wrapped-value)<.5f*axis.signal_width_min;
        }
        next.closure_rate=(value-next.closure)*inverse;next.closure=value;
    }
    if(p.use_target_id==1 && designation.target_id!=-1)next.associated_id=designation.target_id;
    next.target_id=-1;state=next;
    return accepted?RadarTrackingResult::accepted:RadarTrackingResult::rejected;
}
}
