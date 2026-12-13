#pragma once
#include "cm_motion.h"
namespace wt_sensor {
// Full numeric141424910..141424c3e. This conditional quadratic position
// interpolation is distinct from source-query pose interpolation14141d250.
inline void cm_visual_position(const float* previous,const float* previous_velocity,
        const float* current,const float* current_velocity,float duration,float elapsed,float* out){
    bool curved=false;float acceleration[3];
    if(duration>0.00009999999747378752f){ //1472aaed0
        float dot=current_velocity[2]*previous_velocity[2]+(current_velocity[1]*previous_velocity[1]+current_velocity[0]*previous_velocity[0]);
        if(dot>0.f){
            float difference[3],residual[3];for(unsigned j=0;j<3;++j){difference[j]=current[j]-previous[j];residual[j]=current[j]-(previous_velocity[j]*duration+previous[j]);}
            float d2=(difference[2]*difference[2]+difference[0]*difference[0])+difference[1]*difference[1];
            float r2=(residual[2]*residual[2]+residual[0]*residual[0])+residual[1]*residual[1];
            if(d2>r2){float scale=2.f/(duration*duration);for(unsigned j=0;j<3;++j)acceleration[j]=residual[j]*scale;curved=true;}
        }
    }
    if(!curved){
        float fraction=magnitude(duration)>4.e-19f?elapsed/duration:0.f;
        for(unsigned j=0;j<3;++j)out[j]=(current[j]-previous[j])*fraction+previous[j];return;
    }
    float time=smax(elapsed,0.f);const float* origin=previous;const float* velocity=previous_velocity;
    if(time>duration){time=time-duration;origin=current;velocity=current_velocity;}
    float half_squared=(time*time)*.5f;
    for(unsigned j=0;j<3;++j)out[j]=acceleration[j]*half_squared+(origin[j]+velocity[j]*time);
}
struct CmVisualState {
    float field71c,elapsed710,countdown714;
    unsigned char helper_enabled735,control78,flag8,flag46c;
    bool helper738_present;
    float rotation678;
};
// Complete logical141424600..141424910 around full-body interpolation
//143459340. The source-query pose helper is not substituted for that child.
// Services may inherit CmAttachmentMath for the actual finite scalar sine/
// cosine branches; interpolation returns false on an unavailable dependency.
template<class Services> inline bool cm_visual_catchup(CmMotionState& motion,const CmBody& previous,
        CmBody& visual,CmBody& interpolation_scratch,CmVisualState& state,float target,float elapsed,bool fused,Services& services){
    if(!(0.f>state.field71c))state.field71c=state.field71c+elapsed;
    state.elapsed710=state.elapsed710+elapsed;
    if(state.helper_enabled735 && state.helper738_present){
        unsigned flags=services.flags_slot108();services.helper_update_141c67e70(flags);
    }
    if(!(0.f>=state.countdown714)){
        state.countdown714=state.countdown714-elapsed;
        if(!(state.countdown714>0.f))state.control78=4;
    }
    if(motion.physics3d8_present && state.flag8!=1 && !state.flag46c)return true;
    float old_time=previous.time,new_time=motion.body244.time;
    float low=old_time,high=new_time,start=0.f,end=1.f;
    if(old_time>new_time){low=new_time;high=old_time;start=1.f;end=0.f;}
    float fraction=start;
    if(target>low){
        if(target>=high)fraction=end;
        else{float width=high-low,delta=0.f;if(magnitude(width)>4.e-19f)delta=((target-low)*(end-start))/width;fraction=start+delta;}
    }
    // Native143459340 does not initialize all124 destination bytes. A carried
    // caller scratch preimage is explicit; never read uninitialized C++ state.
    if(!services.interpolate_body_143459340(previous,motion.body244,fraction,interpolation_scratch))return false;
    __builtin_memcpy(&visual,&interpolation_scratch,sizeof(CmBody));
    // Reload native histories after the body child before deriving position.
    float duration=motion.body244.time-previous.time;
    float time=smin(smax(0.f,target-previous.time),duration);
    cm_visual_position(previous.position,previous.velocity,motion.body244.position,motion.body244.velocity,duration,time,visual.position);
    if(magnitude(state.rotation678)>=0x1p-23f){ //1472a929c
        float half=state.rotation678*.5f,sine,cosine;
        if(!services.sine(half,fused,sine) || !services.cosine(half,fused,cosine))return false;
        float x=visual.quaternion[0],y=visual.quaternion[1],z=visual.quaternion[2],w=visual.quaternion[3];
        visual.quaternion[0]=x*cosine-w*sine;visual.quaternion[1]=y*cosine-z*sine;
        visual.quaternion[2]=y*sine+z*cosine;visual.quaternion[3]=x*sine+w*cosine;
    }
    return true;
}
}
