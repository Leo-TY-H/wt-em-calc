#pragma once
#include "response_math.h"
namespace wt_sensor {
struct IrReleaseLimits {
    bool second_lookup_only=false;
    float field1a8=2147440000.f,field1b8=2147440000.f;
    float gear[2]={0.f,1.f},bay[2]={0.f,1.f};
    float speed[2]={-2147440000.f,2147440000.f};
};
//14147f7b0. selected(channel,ownerKindZero,slot3394,allowUnavailable,...)
// must be the real14147f230 selection over the loaded gun array. Scalar/pair
// services are the selected gun's actual virtual fields, read in native order.
template<class Services> inline unsigned ir_release_limits(unsigned channel,bool owner_kind_zero,
        signed char slot3394,IrReleaseLimits& limits,Services& services){
    unsigned long long gun=0;bool found=false;
    if(!services.selected(channel,owner_kind_zero,slot3394,false,gun,found))return 2;
    if(found){
        if(!services.scalar(gun,0x1a8,limits.field1a8))return 2;
        if(!services.scalar(gun,0x1b8,limits.field1b8))return 2;
        if(!services.pair(gun,0x1c0,limits.gear))return 2;
        if(!services.pair(gun,0x1c8,limits.bay))return 2;
        if(!services.pair(gun,0x1b0,limits.speed))return 2;
        limits.second_lookup_only=false;
    }else{
        if(!services.selected(channel,owner_kind_zero,slot3394,true,gun,found))return 2;
        if(found)limits.second_lookup_only=true; //Neither lookup: preserve caller's initial flag.
    }
    return 0;
}
struct IrReleaseGearState {
    unsigned descriptor_count;int component_count;
    const unsigned long long* components;void* context;
    unsigned (*component_d0)(void*,unsigned long long,bool,bool&);
    unsigned long long flags1860;
    unsigned char paramc4,paramfc,param134,param16c,param1a4,param1dc,param214;
};
//140e031c0(unit,false), the exact invocation used by weapon release. The
// optional message/UI arm is unreachable for this false argument.
inline unsigned ir_release_gear_query(const IrReleaseGearState& state,bool& result){
    if(state.descriptor_count>=13 && state.component_count>0){
        if(!state.components || !state.component_d0)return 2;
        for(unsigned j=0;j<unsigned(state.component_count);++j){bool value=false;
            if(state.component_d0(state.context,state.components[j],true,value))return 2;
            if(value){result=false;return 0;}}
    }
    unsigned flags=unsigned(state.flags1860);
    if((flags&0x10000000u) && (state.paramc4==1 || (state.paramfc&1))){result=true;return 0;}
    if((flags&0x20000000u) && (state.param134==1 || (state.param16c&1))){result=true;return 0;}
    if((flags&0x40000000u) && (state.param1a4==1 || (state.param1dc&1))){result=true;return 0;}
    result=((flags>>30)&1)&state.param214;return 0;
}
struct IrReleaseFlightState {
    float gear2b50,bay2b64,field8264,heightcfc;
    double field8688,velocity15b0[3];
};
struct IrReleaseAtmosphere {float height23d00,density23cfc,density23cec;};
inline float ir_release_fraction(float value){
    float scaled=value*255.f;
    int quantized=scaled>=-2147483648.f && scaled<2147483648.f?int(scaled):(-2147483647-1);
    if(quantized<=0)quantized=0;if(quantized>=255)quantized=255;
    return float(quantized)*.003921568859368563f; //1472ab020/1472ab024
}
//14148c230..14148c406 and14148d368..14148d426. This is the common reached
// branch for channels7,8,9,14; bomb/torpedo-specific branches are separate.
inline bool ir_release_flight_admitted(const IrReleaseLimits& limits,const IrReleaseFlightState& state,
        const IrReleaseAtmosphere& atmosphere,bool gear_query){
    bool gear_reject=false;
    if(gear_query){float gear=ir_release_fraction(state.gear2b50);gear_reject=true;
        if(gear>=limits.gear[0]+fvalue(0xb4000000u))gear_reject=gear>limits.gear[1]+fvalue(0x34000000u);}
    float bay=ir_release_fraction(state.bay2b64);
    float h=smin(state.heightcfc,atmosphere.height23d00);
    float polynomial=fvalue(0x2087030au)*h; //1472b72d8
    polynomial=(polynomial+fvalue(0xa98367b7u))*h; //1472b72dc
    polynomial=(polynomial+fvalue(0x3172a92du))*h; //1472b72e0
    polynomial=(polynomial+fvalue(0xb8c932b3u))*h; //1472b72e4
    polynomial=polynomial+1.f;
    if(limits.second_lookup_only || state.field8264>limits.field1a8)return false;
    //Native JBE accepts unordered forfield8264; SETB rejects unordered for8688.
    if(!(double(limits.field1b8)>=state.field8688) || gear_reject)return false;
    if(!(bay>=limits.bay[0]+fvalue(0xb4000000u)) || bay>limits.bay[1]+fvalue(0x34000000u))return false;
    double speed_squared=state.velocity15b0[1]*state.velocity15b0[1]+state.velocity15b0[0]*state.velocity15b0[0];
    speed_squared=state.velocity15b0[2]*state.velocity15b0[2]+speed_squared;
    float speed=float(__builtin_sqrt(speed_squared));
    float maximum=smax(state.heightcfc,atmosphere.height23d00);
    float density=(atmosphere.height23d00*atmosphere.density23cfc)*polynomial;
    density=density/(maximum*atmosphere.density23cec);
    float adjusted=__builtin_sqrtf(density)*speed;
    if(!(adjusted>=limits.speed[0]))return false;
    return !(adjusted>limits.speed[1]); //Native final JBE accepts unordered.
}
//Initial native request gate before selection/limits. CM channel14 sets
//selected_cm=true only after its exact +80/+78/+88 channel queries.
inline bool ir_release_requested(bool trigger,int request_mode,bool selected_cm,unsigned char ownerf69){
    return trigger && (request_mode==0 || selected_cm) && !(ownerf69&0x20);
}
}
