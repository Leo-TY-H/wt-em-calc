#pragma once
#include "cm_motion.h"
namespace wt_sensor {
struct CmCatchupWorld {
    unsigned char warning_posted;float physics_step3b0;int maximum_steps1d84;
};
inline bool cm_body_position_velocity_valid(const CmBody& body){
    // 14142447a..1414245ab: threshold checks first, then explicit NaN bits.
    // Constants1472b74c0=1e6 and1472b92e0=3000; equality is rejected.
    for(unsigned j=0;j<3;++j)if(magnitude(body.position[j])>=1000000.f)return false;
    for(unsigned j=0;j<3;++j)if(magnitude(body.velocity[j])>=3000.f)return false;
    for(unsigned j=0;j<3;++j){unsigned bits;__builtin_memcpy(&bits,body.position+j,4);if((bits&0x7fffffffu)>0x7f800000u)return false;}
    for(unsigned j=0;j<3;++j){unsigned bits;__builtin_memcpy(&bits,body.velocity+j,4);if((bits&0x7fffffffu)>0x7f800000u)return false;}
    return true;
}
// Complete common scheduler1414242e0..141424600, reached from current Rocket
// virtual+110141412fb0. Its virtual+118 is1414133b0 (cm_motion_step).
// Properties are queried before both the clock and iteration gates on every
// iteration, including the final non-stepping iteration. The previous record
// is a complete124-byte snapshot, not merely a pose or query-time reconstruction.
// Services retain native call order: warning_144103ae0(double),
// properties_slot1b0(), motion_slot118(body,target,step,1),
// visual_catchup_141424600(target,elapsed). Physical child failures must be
// carried by the service's dependency latch; they are not successful no-motion.
template<class Services> inline void cm_motion_catchup(CmMotionState& state,CmBody& previous1c8,
        CmCatchupWorld& world,float requested,Services& services){
    float original_time=state.body244.time;
    float target=smin(original_time+.5f,requested); //146c7b504, MINSS order.
    if((target<requested || target>requested) && !world.warning_posted){
        world.warning_posted=1;services.warning_144103ae0(static_cast<double>(requested-original_time));
    }
    float step=state.physics3d8_present?world.physics_step3b0:0.02083333395421505f; //1472b92b4
    unsigned iterations=0;
    for(;;){
        bool properties_present=services.properties_slot1b0();float time=state.body244.time;
        if(!properties_present || time>=target)break;
        ++iterations;int signed_iterations;__builtin_memcpy(&signed_iterations,&iterations,4);
        if(signed_iterations>=world.maximum_steps1d84)break;
        __builtin_memcpy(&previous1c8,&state.body244,sizeof(CmBody));
        unsigned char continued=services.motion_slot118(state.body244,time+step,step,1);
        if(!continued)state.body244.time=state.body244.time+step;
        if(!cm_body_position_velocity_valid(state.body244)){state.body244.time=target;break;}
    }
    services.visual_catchup_141424600(target,state.body244.time-original_time);
}
}
