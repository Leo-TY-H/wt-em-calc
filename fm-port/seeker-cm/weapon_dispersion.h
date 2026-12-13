#pragma once
#include "release_math.h"
namespace wt_sensor {
struct WeaponDispersion {
    float scale,horizontal_gain,vertical_gain,horizontal_offset,vertical_offset;
    float gun_horizontal,gun_vertical,ammunition_horizontal,ammunition_vertical;
    float frame[12],elevation_bias;
};
// 1437d95c0..1437d9a08. Caller supplies the 256 (slope,intercept) pairs
// actually read at 147b24800 and the mutable caller-owned seed. The update is
// NOT the seeker Weyl increment: table selection uses an LCG of the old seed,
// while phase hashing uses old_seed+9e3779b9 without storing that sum.
inline bool weapon_dispersion(const WeaponDispersion& p,const float* table,u32& seed,
                              bool fused,float* direction){
    u32 phase_seed=seed+0x9e3779b9u,next=seed*0x41c64e6du+0x62cb61feu;
    unsigned index=(next>>23)&255u;float slope=table[2*index],intercept=table[2*index+1];
    float horizontal=p.ammunition_horizontal>0.0f?p.ammunition_horizontal:p.gun_horizontal;
    float vertical=p.ammunition_vertical>0.0f?p.ammunition_vertical:p.ammunition_horizontal;
    if(!(p.ammunition_vertical>0.0f) && !(p.ammunition_horizontal>0.0f))
        vertical=p.gun_vertical>0.0f?p.gun_vertical:p.gun_horizontal;
    u32 mixed=phase_seed^(phase_seed>>16);
    unsigned long long product=static_cast<unsigned long long>(mixed)*0x21f0aaadu;
    u32 word=u32(product)^u32(product>>32);
    float phase=fvalue(0x3f800000u|(word>>9));phase=phase*6.2831854820251465f+-6.2831854820251465f;
    float sine,cosine;release_phase_trig(phase,sine,cosine);
    float magnitude_=(slope*float((next>>16)&127u)+intercept)*.01745329238474369f;
    vertical=(vertical*p.scale)*p.vertical_gain+p.vertical_offset;
    horizontal=(horizontal*p.scale)*p.horizontal_gain+p.horizontal_offset;
    float h,v,bias=p.elevation_bias;
    if(!release_sine(horizontal*magnitude_,fused,h))return false;
    h=h*cosine;
    float inclination=response_asin(smin(smax(-1.f,p.frame[1]),1.f));
    float limit=1.5707963705062866f-inclination;
    if(1.5707963705062866f<inclination+bias)bias=limit;
    if(!release_sine(magnitude_*vertical,fused,v))return false;
    v=v*sine;float raised;
    if(!release_sine(bias,fused,raised))return false;
    v=raised+v;float forward2=1.f-(h*h+v*v);
    float forward=forward2>0.f?__builtin_sqrtf(forward2):0.f;
    float result[3];
    result[0]=(p.frame[6]*h+p.frame[3]*v)+p.frame[0]*forward;
    result[1]=(p.frame[7]*h+p.frame[4]*v)+p.frame[1]*forward;
    result[2]=(h*p.frame[8]+v*p.frame[5])+p.frame[2]*forward;
    float length=__builtin_sqrtf(result[2]*result[2]+(result[1]*result[1]+result[0]*result[0]));
    float inverse=length>3.99999987306209e-19f?1.f/length:0.f;
    for(unsigned i=0;i<3;++i)direction[i]=result[i]*inverse;
    seed=next;return true;
}
}
