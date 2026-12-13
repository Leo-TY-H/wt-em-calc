#pragma once
#include "radar_properties.h"
#include "ir_world_inertial.h"
namespace wt_sensor {
struct RadarParentProperties {
    float warmup_time,work_time,lock_timeout,lock_distance;
    unsigned char uncage_before_launch,inertial_navigation,lock_after_launch,permanently_activated,reacquire_target,use_target_velocity;
};
struct RadarParentPhase {unsigned phase;float change_time;};
inline bool radar_parent_properties_view(const unsigned char* image,unsigned size,RadarParentProperties& output){
    if(!image || size<0x3a)return false;RadarParentProperties p{};
    p.warmup_time=radar_property_float(image,0x24);p.work_time=radar_property_float(image,0x28);p.uncage_before_launch=image[0x2c];p.inertial_navigation=image[0x2d];p.lock_after_launch=image[0x2e];p.permanently_activated=image[0x2f];
    p.lock_timeout=radar_property_float(image,0x30);p.lock_distance=radar_property_float(image,0x34);p.reacquire_target=image[0x38];p.use_target_velocity=image[0x39];output=p;return true;
}
// 145524c20..145524e39: activation is a strict timeout, signed angular and
// distance test against the navigation point. No guessed 'pitbull range'.
inline void radar_phase_before_observation(const RadarParentProperties& p,float head_cosine_square,
        const IrInertialState& navigation,const float* position,const float* head_direction,
        float age,float old_time,float now,RadarParentPhase& state){
    if(state.phase<2){
        bool activate=false;
        if(p.inertial_navigation==1 && navigation.valid){
            if(p.lock_timeout<age){float delta[3];for(unsigned j=0;j<3;++j)delta[j]=(navigation.offset[j]+navigation.point[j])-position[j];
                float square=(delta[2]*delta[2]+delta[1]*delta[1])+delta[0]*delta[0];
                float dot=(delta[2]*head_direction[2]+delta[1]*head_direction[1])+delta[0]*head_direction[0];
                activate=head_cosine_square*square<magnitude(dot)*dot && square<p.lock_distance*p.lock_distance;
            }
        }else activate=p.lock_timeout<age;
        if(activate){state.phase=2;state.change_time=now;}
    }else if(state.phase==4){
        // ROUNDSS immediate0xB is truncation toward zero, including negatives.
        if(now-__builtin_truncf(now)<old_time-__builtin_truncf(old_time)){state.phase=2;state.change_time=now;}
    }
}
// Exact current table1473d4948, indexed by parent phase0..4.
inline unsigned radar_phase_mode(unsigned phase){const unsigned modes[5]={5,6,7,8,6};return phase<5?modes[phase]:0;}
// The phase transition after the seeker/INS branch at14552532e onward.
// Return true when the native phase0/4 path may consume projected designation;
// this is not a substitute for its designation validity/range checks.
inline bool radar_phase_after_observation(const RadarParentProperties& p,bool tracking,float now,
        float scan_half_sector,float antenna_half0,float antenna_half1,RadarParentPhase& state){
    if(tracking){state.phase=3;return false;}
    if(state.phase==0)return true;
    if(p.reacquire_target==1){
        if(state.phase==3){state.phase=2;state.change_time=now;}
        else if(state.phase==2){if(scan_half_sector<=smin(antenna_half0,antenna_half1)){state.phase=4;return true;}}
        else if((state.phase&0xfffffffbu)==0)return true;
    }else state.phase=3;
    return false;
}
}
