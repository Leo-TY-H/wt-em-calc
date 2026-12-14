#pragma once
#include "cm_attachment.h"
#include "weapon_random.h"
namespace wt_sensor {
//143c40890..143c40bd8. This launch-quaternion variation is distinct from the
//gun's release-direction variation. `table` is the native256 slope/intercept
//pairs at147b25000..147b25800 (SHA256
//b50a7d8183c1166f5fcf8e815dc317280fb96dad0fb519664d0f5317c8f9b580).
//Motor packets supply deviation+1e4; CM profiles contain15 or25. Factor is
//props+a54 times the applicable owner factor, computed by141416040.
//Local seed is body+45c and is NOT written back. A zero seed alone advances
//the shared stream. Negative deviation returns before any draws or stores.
template<class Math> inline bool cm_launch_quaternion_with_math(float deviation,float factor,
        unsigned source_seed,unsigned& shared_seed,const float* table,bool fused,float* quaternion,Math& math){
    if(0.f>deviation)return true;
    if(!table)return false;
    unsigned local=source_seed;
    if(!local){shared_seed+=0x9e3779b9u;local=weapon_hash_word(shared_seed)>>1;}
    unsigned next=local*0x41c64e6du+0x3039u,index=(next>>23)&255u;
    float sample=float((next>>16)&127u)*table[index*2]+table[index*2+1];
    unsigned mixed=weapon_hash_word(next+0x9e3779b9u);
    float phase=fvalue(0x3f800000u|(mixed>>9));phase=phase*6.2831854820251465f+-6.2831854820251465f;
    float sine_phase,cosine_phase;release_phase_trig(phase,sine_phase,cosine_phase);
    float norm=__builtin_sqrtf(sine_phase*sine_phase+cosine_phase*cosine_phase);
    float inverse=norm>4.e-19f?1.f/norm:0.f;
    float angle=((factor*.008726646192371845f)*deviation)*sample; //1472ab048
    float sine,cosine;if(!math.sine(angle,fused,sine))return false;
    float scaled=sine*inverse,q=scaled*cosine_phase,p=scaled*sine_phase;
    if(!math.cosine(angle,fused,cosine))return false;
    float x=quaternion[0],y=quaternion[1],z=quaternion[2],w=quaternion[3];
    quaternion[0]=(q*y+cosine*x)-p*z;
    quaternion[1]=(y*cosine+w*p)-x*q;
    quaternion[2]=p*x+(z*cosine+q*w);
    quaternion[3]=cosine*w-(q*z+p*y);
    return true;
}
inline bool cm_launch_quaternion(float deviation,float factor,unsigned source_seed,
        unsigned& shared_seed,const float* table,bool fused,float* quaternion){
    CmAttachmentMath math;return cm_launch_quaternion_with_math(deviation,factor,source_seed,shared_seed,table,fused,quaternion,math);
}
struct CmLaunchVelocityProperties {
    unsigned motor_count;float first_motor_start;
    unsigned char use_start_speed;float start_speed,deviation;
    float inherited_lateral_multiplier; //global147b27c00, not an authored drag.
};
//Complete143c40380..143c4088b. Input velocity is converted with the original
//quaternion expressions, receives longitudinal startSpeed and lateral
//variation, then is converted back. No normalization or world-physics formula
//is substituted. The source seed is again read without updating body+45c.
template<class Math> inline bool cm_launch_velocity_with_math(const CmLaunchVelocityProperties& p,
        const float* quaternion,float factor,unsigned source_seed,unsigned& shared_seed,
        const float* table,bool fused,float* velocity,Math& math){
    float x=quaternion[0],y=quaternion[1],z=quaternion[2],w=quaternion[3];
    //The world-to-local half uses the constant -2 at 143c40407 (the inverse rotation);
    //the local-to-world tail below doubles with +2.
    float z2=z+z,xz2=x*z2,w2=-2.f*w,yw2=y*w2,xw2=x*w2,zw2=w2*z;
    float ww=w*w,base=(ww+ww)+-1.f;
    float zz=z*z,mzz=(zz+zz)+base,y2=y+y,yx2=y2*x;
    float yy=y*y,myy=(yy+yy)+base,xx=x*x,mxx=(xx+xx)+base,zy2=z2*y;
    float vx=velocity[0],vy=velocity[1],vz=velocity[2];
    float local_z=((xz2-yw2)*vx+(xw2+zy2)*vy)+vz*mzz;
    float local_y=((yx2+zw2)*vx+(zy2-xw2)*vz)+vy*myy;
    float local_x=vx*mxx+((yx2-zw2)*vy+(yw2+xz2)*vz);
    float lateral=!(0.f>=p.first_motor_start)?1.f:p.inherited_lateral_multiplier;
    if(!p.motor_count)lateral=p.inherited_lateral_multiplier;
    local_x=local_x+(p.use_start_speed?p.start_speed:200.f); //146ca51b4
    local_y=local_y*lateral;local_z=local_z*lateral;
    if(!(0.f>=p.deviation)){
        if(!table)return false;unsigned local=source_seed;
        if(!local){shared_seed+=0x9e3779b9u;local=weapon_hash_word(shared_seed)>>1;}
        unsigned next=local*0x41c64e6du+0x3039u,index=(next>>23)&255u;
        float sample=float((next>>16)&127u)*table[index*2]+table[index*2+1];
        float angle=((factor*.01745329238474369f)*p.deviation)*sample; //1472aaed8
        unsigned mixed=weapon_hash_word(next+0x9e3779b9u);
        float phase=fvalue(0x3f800000u|(mixed>>9));phase=phase*6.2831854820251465f+-6.2831854820251465f;
        float sine_phase,cosine_phase;release_phase_trig(phase,sine_phase,cosine_phase);
        float sine;if(!math.sine(angle,fused,sine))return false;
        float speed=sine*local_x;local_y=local_y+sine_phase*speed;local_z=local_z+speed*cosine_phase;
    }
    //Recomputed doubled-X/Y products and addition order match the native tail;
    //using a generic quaternion matrix multiply changes rounding here.
    float y2w=y2*w,x2=x+x,x2w=x2*w,x2y=x2*y,z2w=z2*w;
    float result_z=mzz*local_z+((x2w+zy2)*local_y+(xz2-y2w)*local_x);
    float result_y=(zy2-x2w)*local_z+(myy*local_y+(x2y+z2w)*local_x);
    float result_x=(y2w+xz2)*local_z+((x2y-z2w)*local_y+mxx*local_x);
    velocity[0]=result_x;velocity[1]=result_y;velocity[2]=result_z;return true;
}
inline bool cm_launch_velocity(const CmLaunchVelocityProperties& properties,const float* quaternion,
        float factor,unsigned source_seed,unsigned& shared_seed,const float* table,bool fused,float* velocity){
    CmAttachmentMath math;return cm_launch_velocity_with_math(properties,quaternion,factor,source_seed,shared_seed,table,fused,velocity,math);
}
}
