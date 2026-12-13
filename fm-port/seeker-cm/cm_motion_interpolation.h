#pragma once
#include "cm_motion.h"
#include "ir_world_shell_pose.h"
namespace wt_sensor {
// Written bytes for semantic comparison of the ordinary current CM visual
// record. Physical old/current records use their own complete state contract.
// This mask is valid only after the Rocket/no-operated/no-guidance/no-physics/
// no-star profile gates have been established; see current-cm-integration.md.
inline bool cm_visual_interpolation_written_byte(unsigned offset){
    return offset<56 || (offset>=64 && offset<80) ||
           (offset>=84 && offset<92) || (offset>=104 && offset<121);
}
struct CmVisualSemanticDomain {bool rocket_class,operated,guidance,physics,star;};
inline bool cm_visual_semantics_confirmed(const CmVisualSemanticDomain& domain){
    return domain.rocket_class && !domain.operated && !domain.guidance && !domain.physics && !domain.star;
}
// Full143459340..1434597c1. Native deliberately writes only the fields below;
// preserve the supplied destination preimage for seed/random, flags/padding,
// density/surface/immersion and final three tail bytes. No quaternion
// normalization occurs in this function (unlike the source-pose interface).
inline bool cm_interpolate_body(const CmBody& previous,const CmBody& current,
        float fraction,bool fused,CmBody& output){
    CmBody result;__builtin_memcpy(&result,&output,sizeof(result));
    for(unsigned j=0;j<3;++j)result.position[j]=(current.position[j]-previous.position[j])*fraction+previous.position[j];
    const float* a=previous.quaternion;const float* b=current.quaternion;
    float dot=(b[3]*a[3]+b[2]*a[2])+(b[1]*a[1]+b[0]*a[0]);
    if(dot>=.9998999834060669f){
        for(unsigned j=0;j<4;++j)result.quaternion[j]=(b[j]-a[j])*fraction+a[j];
    }else if(dot<=-.9998999834060669f || dot!=dot){ // UCOMISS/JBE includes unordered.
        for(unsigned j=0;j<4;++j)result.quaternion[j]=(b[j]+a[j])*fraction-a[j];
    }else{
        float angle,sine,old_sine,new_sine;
        if(!ir_shell_acos(magnitude(dot),angle) || !release_sine(angle,fused,sine) ||
           !release_sine((1.f-fraction)*angle,fused,old_sine))return false;
        float inverse=1.f/sine,old_weight=old_sine*inverse,old_scaled[4];
        for(unsigned j=0;j<4;++j)old_scaled[j]=a[j]*old_weight;
        if(!release_sine(angle*fraction,fused,new_sine))return false;
        float new_weight=new_sine*inverse;
        for(unsigned j=0;j<4;++j){float endpoint=dot<0.f?fvalue(fbits(b[j])^0x80000000u):b[j];result.quaternion[j]=endpoint*new_weight+old_scaled[j];}
    }
    for(unsigned j=0;j<3;++j){result.velocity[j]=(current.velocity[j]-previous.velocity[j])*fraction+previous.velocity[j];result.omega[j]=(current.omega[j]-previous.omega[j])*fraction+previous.omega[j];}
    result.time=(current.time-previous.time)*fraction+previous.time;
    for(unsigned j=0;j<4;++j)result.clocks[j]=(current.clocks[j]-previous.clocks[j])*fraction+previous.clocks[j];
    result.distance=(current.distance-previous.distance)*fraction+previous.distance;
    result.water_distance=(current.water_distance-previous.water_distance)*fraction+previous.water_distance;
    float old_tail,current_tail;__builtin_memcpy(&old_tail,previous.tail,4);__builtin_memcpy(&current_tail,current.tail,4);
    float tail=(current_tail-old_tail)*fraction+old_tail;__builtin_memcpy(result.tail,&tail,4);
    __builtin_memset(result.tail+4,0,13);__builtin_memcpy(&output,&result,sizeof(result));return true;
}
}
