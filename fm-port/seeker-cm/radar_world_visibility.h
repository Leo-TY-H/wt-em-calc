#pragma once
#include "radar_observation_return.h"
namespace wt_sensor {
struct RadarVisibilitySettings {unsigned char chaff_line_of_sight;float chaff_attenuation_power;};
// Visibility branch14413faaf..14413fea7. Services::ray must perform14413ffb0
// (or its native direct-ray arm), preserving both float outputs, and return
// its original clear byte separately from dependency status. No ray is omitted
// merely because an earlier one blocked. The consumer's cache record persists.
//Current missile observer1441557d0 setsaggregate+178=NULL at
//1441567a3/144156e2c/1441574d2. Aggregators forward this tosourcequery+168;
//14413fb39/fd90 therefore passNULL to14413ffb0. Missile rays use its direct
//1413d97b0 arm even though initializedglobal14808da4d isTRUE.
template<class Services,class Math> inline bool radar_return_visibility(const unsigned char* mode,
        const unsigned char* new_query,const float* frame,float tree_coefficient,float now,
        const RadarVisibilitySettings& settings,RadarReturnVisibility& output,Services& services,Math& math){
    if(output.valid)return true;RadarReturnVisibility out=output;out.valid=1;out.clear=1;out.weight=1.f;
    float query[54];__builtin_memcpy(query,new_query,216);const float* tx=query+9;const float* rx=query+25;
    float delta[3],direction[3];for(unsigned j=0;j<3;++j)delta[j]=frame[21+j]-tx[j];
    float length=__builtin_sqrtf((delta[2]*delta[2]+delta[1]*delta[1])+delta[0]*delta[0]);length=smax(length,1.f);float inverse=1.f/length;
    for(unsigned j=0;j<3;++j)direction[j]=delta[j]*inverse;
    float base=frame[10],exponent=0.f;unsigned char clear=0;
    if(!services.ray(1,tx,direction,length,tree_coefficient,now,base,exponent,clear))return false;
    if(!clear)out.clear=0;else if(exponent>0.f){if(!math.power(base,exponent,out.weight))return false;}
    bool veto=false;unsigned family=radar_return_word(mode,0x124);
    if(!services.visibility_veto(rx,frame+3,frame[9],unsigned(1)<<(family&31),veto))return false;if(veto)out.clear=0;
    if(settings.chaff_line_of_sight==1){float end[3],value,factor;for(unsigned j=0;j<3;++j)end[j]=frame[6+j]*frame[10]+tx[j];
        if(!services.chaff(tx,end,value) || !math.power(value,settings.chaff_attenuation_power,factor))return false;out.weight=factor*out.weight;
    }
    float dx=tx[0]-rx[0],dy=tx[1]-rx[1],dz=tx[2]-rx[2];
    if((dz*dz+dy*dy)+dx*dx<=1.f)out.weight=out.weight*out.weight;
    else{
        for(unsigned j=0;j<3;++j)delta[j]=frame[21+j]-rx[j];
        length=__builtin_sqrtf((delta[2]*delta[2]+delta[1]*delta[1])+delta[0]*delta[0]);length=smax(length,1.f);inverse=1.f/length;
        for(unsigned j=0;j<3;++j)direction[j]=delta[j]*inverse;
        base=frame[9];exponent=0.f;clear=0;
        if(!services.ray(0,rx,direction,length,tree_coefficient,now,base,exponent,clear))return false;
        if(!clear)out.clear=0;else if(exponent>0.f){float factor;if(!math.power(base,exponent,factor))return false;out.weight=factor*out.weight;}
        if(settings.chaff_line_of_sight==1){float end[3],value,factor;for(unsigned j=0;j<3;++j)end[j]=frame[3+j]*frame[9]+rx[j];
            if(!services.chaff(rx,end,value) || !math.power(value,settings.chaff_attenuation_power,factor))return false;out.weight=factor*out.weight;
        }
    }
    output=out;return true;
}
}
