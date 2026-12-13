#pragma once
#include "radar_properties.h"
#include "signature.h"
namespace wt_sensor {
// 145523700..1455239e3: the radar-guidance source's radarIntercept response.
// Loaded properties are the radar root +0x80 within its owning guidance object.
// The global emitted-band masks and sidelobe switch remain explicit inputs.
inline bool radar_emitted_response(const unsigned char* properties,unsigned property_size,const RadarTrackingState& state,
        const float* incoming,unsigned family,unsigned mask,unsigned global_mask0,unsigned global_mask1,
        unsigned char sidelobes,bool fused,float& output){
    if(property_size<0x408)return false;float result=0.f;
    if(family!=2 || radar_property_word(properties,0)!=1 || properties[4]!=0){output=result;return true;}
    unsigned count=radar_property_word(properties,0x10);if(state.channel>=count || state.channel>=2)return false;
    const unsigned char* mode=properties+0x14+state.channel*0x1c0;
    if(mode[0x40]!=1 || !(radar_property_word(mode,0x12c)&mask) || !((global_mask0|global_mask1)&mask)){output=result;return true;}
    float sy,sp,cy,cp;head_half_trig(state.shared.angles[0],sy,cy);head_half_trig(state.shared.angles[1],sp,cp);
    // The packed current code includes its zero third angle in these products.
    float c=(cy*1.f)*sp-(sy*0.f)*cp,d=(cy*1.f)*cp-(sy*0.f)*sp;
    float a=(cy*0.f)*cp+(sy*1.f)*sp,b=(cy*0.f)*sp+(sy*1.f)*cp;
    float z=a*c-d*b;z=z+z;float y=c*d+b*a;y=y+y;float x=d*d+a*a;x=(x+x)+(-1.f);
    float length=__builtin_sqrtf((z*z+y*y)+x*x),inverse=length>4.e-19f?1.f/length:0.f;
    float cosine=((z*incoming[2]+y*incoming[1])+x*incoming[0])*inverse;
    float signed_square=magnitude(cosine)*cosine,beam=radar_property_float(mode,4);
    if(signed_square>magnitude(beam)*beam)result=1.f;
    else{result=response_exp((signed_square+(-1.f))*radar_property_float(mode,8),fused);if(sidelobes==1)result=smax(result,radar_property_float(mode,12));}
    output=(result*radar_property_float(mode,0x3c))*radar_property_float(mode,0x38);return true;
}
// 1455261b0..145526275: guidance virtual+0x40 merged by Rocket1414158e0.
// Phase2..4 emits; metadata is the owning guidance property +0x20, kept opaque.
inline bool radar_guidance_signature(const unsigned char* properties,unsigned size,const RadarTrackingState& state,
        unsigned phase,unsigned metadata,const float* incoming,unsigned family,unsigned mask,
        unsigned global_mask0,unsigned global_mask1,unsigned char sidelobes,bool fused,Record& output){
    if(size<0x408 || state.channel>=radar_property_word(properties,0x10) || state.channel>=2)return false;
    Record result{};float response=0.f;
    if(phase>=2 && phase<=4 && !radar_emitted_response(properties,size,state,incoming,family,mask,global_mask0,global_mask1,sidelobes,fused,response))return false;
    __builtin_memcpy(result.bytes,&response,4);for(unsigned j=0;j<3;++j){float v=-incoming[j];__builtin_memcpy(result.bytes+4+j*4,&v,4);}
    unsigned bands=(global_mask0|global_mask1|radar_property_word(properties,0x140+state.channel*0x1c0))&mask;
    __builtin_memcpy(result.bytes+52,&bands,4);__builtin_memcpy(result.bytes+56,&metadata,4);output=result;return true;
}
}
