#pragma once
#include "cm_record_body.h"
#include "cm_motion_catchup.h"
#include "cm_motion_interpolation.h"
namespace wt_sensor {
//141424cf0, creation-time catchup. It advances at most one default tick toward
//clock388; the normal per-frame scheduler has a different half-second cap and
//visual-position correction and must not replace this function.
template<class Services> inline bool cm_initial_catchup(unsigned char* body,
        unsigned reference_epoch,float physics_step,int maximum_steps,bool fused,
        CmBody& interpolation_scratch,Services& services){
    if(!body)return false;
    float original=cm_image_load<float>(body,0x278),clock=cm_image_load<float>(body,0x388);
    float amount=smin(smax(0.f,clock-original),0.02083333395421505f);
    unsigned long long owner=cm_image_load<unsigned long long>(body,0x58);
    if(((unsigned(owner)&1u)|reference_epoch)!=cm_image_load<unsigned>(body,0x64)){
        if(!services.refresh_owner(body))return false;owner=cm_image_load<unsigned long long>(body,0x58);
    }
    float target=amount+original,lag=0.f;unsigned char owner_flag=0;
    if((owner&~1ull) && !services.owner_flag58(owner&~1ull,owner_flag))return false;
    if(!(owner&~1ull) || !(owner_flag&2))lag=smax(0.f,clock-target);
    cm_image_store(body,0x38c,lag);body[0x3b0]=0;
    if(!(amount>0.f))return true;
    __builtin_memcpy(body+0x390,body+0x244,12);__builtin_memcpy(body+0x39c,body+0x250,16);
    cm_image_store(body,0x3ac,original);body[0x3b0]=1;
    float step=cm_image_load<unsigned long long>(body,0x3d8)?physics_step:0.02083333395421505f;
    unsigned iterations=0;
    for(;;){bool present=false;if(!services.properties_slot1b0(body,present))return false;
        float time=cm_image_load<float>(body,0x278);if(!present || target<=time)break;
        ++iterations;int signed_iterations;__builtin_memcpy(&signed_iterations,&iterations,4);if(signed_iterations>=maximum_steps)break;
        __builtin_memcpy(body+0x1c8,body+0x244,124);unsigned char continued=0;
        if(!services.motion_slot118(body,time+step,step,1,continued))return false;
        if(!continued)cm_image_store(body,0x278,cm_image_load<float>(body,0x278)+step);
        CmBody state;__builtin_memcpy(&state,body+0x244,124);
        if(!cm_body_position_velocity_valid(state)){cm_image_store(body,0x278,target);break;}
    }
    float current_time=cm_image_load<float>(body,0x278);
    cm_image_store(body,0x710,(current_time-original)+cm_image_load<float>(body,0x710));
    CmBody previous,current;__builtin_memcpy(&previous,body+0x1c8,124);__builtin_memcpy(&current,body+0x244,124);
    float low=previous.time,high=current.time,start=0.f,end=1.f;
    if(previous.time>current.time){low=current.time;high=previous.time;start=1.f;end=0.f;}
    float fraction=start;
    if(target>low){if(target>=high)fraction=end;
        else{float delta=0.f,width=high-low;if(magnitude(width)>4.e-19f)delta=((target-low)*(end-start))/width;fraction=start+delta;}}
    if(!cm_interpolate_body(previous,current,fraction,fused,interpolation_scratch))return false;
    __builtin_memcpy(body+0x2c0,&interpolation_scratch,124);return true;
}
}
