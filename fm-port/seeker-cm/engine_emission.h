#pragma once
#include "response_math.h"
namespace wt_sensor {
// Loaded native fields, not a second physical engine model. Current .69 functions:
// 143165180 engine output, 144c58a60 turbine lookup, 144c58560 turbine table.
struct TurbineMode {float coordinate,inverse_interval;unsigned index;};
struct TurbineSignature {
    const float* density;unsigned density_count;
    const float* speed;unsigned speed_count;
    const float (*cells)[4];unsigned cell_count;
    float bases[4],maximum_afterburner,maximum_omega;
    bool modes_enabled;const TurbineMode* modes;unsigned mode_count;
    const float (*mode_values)[5];
};
struct EngineSignatureProperties {
    unsigned kind;float power,thrust,nominal_omega,inverse_omega,boost;
    unsigned afterburner_mode;unsigned char afterburner_enabled;
};
struct EngineSignatureEnvironment {
    unsigned char precise;double altitude,longitudinal_speed;
    float mach,altitude_limit,density_scale;
};
struct EngineEmission {float power,thrust,afterburner;};
struct TurbineEmission {float thrust,boost,torque;};
// The emission caller initializes both table indices to zero for each query.
// Grid cells preserve the native next-column access even for a one-column grid;
// a loaded multi-cell table therefore supplies its original padding as well.
inline void emission_table(const TurbineSignature& t,float density,float speed,
                           float* result,unsigned* indices){
    if(!t.cell_count){for(unsigned k=0;k<4;++k)result[k]=t.bases[k];return;}
    if(t.cell_count==1){for(unsigned k=0;k<4;++k)result[k]=t.cells[0][k]*t.bases[k];return;}
    unsigned i=indices[0],j=indices[1];
    while(i+2<t.density_count && density<t.density[i+1])indices[0]=++i;
    while(i && density>t.density[i])indices[0]=--i;
    while(j+2<t.speed_count && speed>t.speed[j+1])indices[1]=++j;
    while(j && (j>=t.speed_count || speed<t.speed[j]))indices[1]=--j;
    float v=t.speed_count>=2?smin(smax(0.f,(speed-t.speed[j])/(t.speed[j+1]-t.speed[j])),1.f):0.f;
    if(t.speed_count<2)j=0;
    float u=t.density_count==1?0.f:smin(smax(0.f,(density-t.density[i])/(t.density[i+1]-t.density[i])),1.f);
    for(unsigned k=0;k<4;++k){
        unsigned a=i*t.speed_count+j;
        float lower=(t.cells[a+1][k]-t.cells[a][k])*v+t.cells[a][k];
        if(t.density_count>1){unsigned b=(i+1)*t.speed_count+j;
            float upper=(t.cells[b+1][k]-t.cells[b][k])*v;
            lower=((t.cells[b][k]-lower)+upper)*u+lower;
        }
        result[k]=lower*t.bases[k];
    }
}
inline TurbineEmission turbine_emission(const TurbineSignature& t,float density,float speed,
                                       float omega,float shaft_fraction,unsigned* indices){
    float values[4];emission_table(t,density,speed,values,indices);
    float ratio=magnitude(t.maximum_omega)>4.e-19f?omega/t.maximum_omega:0.f;
    float mode[3]={0.f,0.f,0.f};
    if(t.modes_enabled && t.mode_count){
        unsigned right=0;
        if(t.mode_count==1 || ratio<=t.modes[0].coordinate)right=0;
        else if(ratio>=t.modes[t.mode_count-1].coordinate)right=t.mode_count-1;
        else{
            unsigned low=0,high=t.mode_count;
            while(low<high){unsigned middle=(low+high)/2;if(ratio<=t.modes[middle].coordinate)high=middle;else low=middle+1;}
            right=low;float weight=(ratio-t.modes[right-1].coordinate)*t.modes[right-1].inverse_interval;
            for(unsigned k=0;k<3;++k){float a=t.mode_values[t.modes[right-1].index][k];mode[k]=(t.mode_values[t.modes[right].index][k]-a)*weight+a;}
            return {mode[0]*values[0],values[1],((mode[2]-mode[1])*shaft_fraction+mode[1])*values[2]};
        }
        for(unsigned k=0;k<3;++k)mode[k]=t.mode_values[t.modes[right].index][k];
    }
    // These are lookup outputs [thrust, boost, torque], in the native order.
    return {mode[0]*values[0],values[1],((mode[2]-mode[1])*shaft_fraction+mode[1])*values[2]};
}
inline EngineEmission engine_emission(const EngineSignatureProperties& p,const TurbineSignature& t,
                                      float omega,bool afterburner,const EngineSignatureEnvironment& env){
    if(p.kind==0 || p.kind==1){
        float base=p.power;if(afterburner && p.afterburner_enabled)base=base*p.boost;
        float ratio=omega*p.inverse_omega;return {(ratio*ratio)*base,0.f,0.f};
    }
    if(p.kind==3){float ratio=omega*p.inverse_omega;float value=(ratio*ratio)*p.thrust;return {0.f,value,value};}
    if(p.kind!=2 && p.kind!=5 && p.kind!=6)return {0.f,0.f,0.f};
    float power,thrust,boost;
    if(env.precise==1){
        float altitude=float(env.altitude),height=smin(altitude,env.altitude_limit);
        float polynomial=2.287190065873038e-19f*height-5.83556030646186e-14f;
        polynomial=polynomial*height+3.5311800150594763e-9f;
        polynomial=polynomial*height-9.593870345270261e-5f;
        polynomial=polynomial*height+1.f;
        float density=((env.altitude_limit*env.density_scale)*polynomial)/smax(altitude,env.altitude_limit);
        unsigned indices[2]={0,0};auto v=turbine_emission(t,density,float(env.longitudinal_speed),omega,1.f,indices);
        thrust=v.thrust;boost=v.boost;power=omega*v.torque;
    }else{power=p.nominal_omega*t.bases[2];thrust=t.bases[0];boost=t.maximum_afterburner;}
    float extra=0.f;
    if(afterburner){if(p.afterburner_enabled==1 && p.afterburner_mode==3)extra=(boost+(-1.f))*thrust;else thrust=boost*thrust;}
    if(env.precise!=1){float ratio=omega*p.inverse_omega,square=ratio*ratio;power=square*power;thrust=thrust*square;extra=extra*square;}
    return {power,thrust,extra};
}
}
