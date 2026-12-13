#pragma once
#include "rocket_signature.h"
#include "projectile_motor.h"
#include "thermal.h"
namespace wt_sensor {
inline float maximum_signature_band(const unsigned char* bands,unsigned count,unsigned slot,unsigned mask){
    float result=0.f;
    for(unsigned j=0;j<count;++j)if(mask&(1u<<j))result=smax(result,signature_float(bands+j*28+slot));
    return result;
}
//143881f70. This maximum helper deliberately ignores envelope age. Its
//radar reflected and emitted terms are combined BEFORE source scaling.
inline Result projectile_max_signature(const unsigned char* p,const Query& q,
        const ThermalSettings* thermal,const ThermalRow* rows,unsigned row_count,bool fused,float& output){
    if(!p)return invalid;float result=0.f;
    if(q.family==1){
        float multiplier=maximum_signature_band(p+0x13c,18,0,q.mask);
        float emission=maximum_signature_band(p+0x13c,18,4,q.mask);
        float own=maximum_signature_band(p+0x13c,18,8,q.mask);
        if((signature_word(p+0x334)|q.radar_mask)&q.mask){
            float aspect=smax(smax(q.radar_positive,q.radar_side),q.radar_negative);
            float body=aspect*signature_float(p+0x344);
            if(p[0x33c]){float radius=smin(q.radius,q.cloud_cap);body=smax(body,radius*radius);}
            emission=emission+body*multiplier;
        }
        emission=emission*q.source_scale;if(!q.include_own)own=0.f;result=own+emission;
    }else if(q.family==3){
        if(q.mask&1)result=smax(0.f,signature_float(p+4));
        unsigned mask=signature_word(p+0x1c)|q.visual_mask;
        if(mask&q.mask){
            float multiplier=(mask&1)?smax(0.f,signature_float(p)):0.f;
            float value=(q.geometry[1]*q.visual_emission)*q.geometry[0];
            result=result+value*multiplier;
        }
    }else if(q.family==4){
        result=maximum_signature_band(p+0x20,10,4,q.mask);
        unsigned mask=signature_word(p+0x138)|q.infrared_mask;
        if(mask&q.mask){
            float factor=1.f;
            if(q.thermal_enabled==1){
                if(!thermal || !thermal_factor(*thermal,q.velocity,rows,row_count,factor,fused))return thermal_dependency;
            }
            float multiplier=maximum_signature_band(p+0x20,10,0,mask);
            float value=((factor*q.infrared_emission)*q.geometry[1])*q.geometry[0];
            result=result+value*multiplier;
        }
    }
    output=result;return ok;
}
//143882d70. Native fixed motor slots have at most four stages, so the ordinary
//current definitions use the scalar MAXSS tail. This maximum is across every
//stage in every motor, not the sum of active thrust or a lifetime integral.
inline Result rocket_max_signature(const unsigned char* p,const Query& q,
        const ProjectileMotor* motors,unsigned motor_count,unsigned default_engine_mask,float engine_multiplier,
        const ThermalSettings* thermal,const ThermalRow* rows,unsigned row_count,bool fused,float& output){
    float result;auto status=projectile_max_signature(p,q,thermal,rows,row_count,fused,result);if(status!=ok)return status;
    if(q.family==4){
        unsigned mask=signature_word(p+0x338);if(!mask)mask=default_engine_mask;mask|=signature_word(p+0x138);
        if(mask&q.mask){
            if(motor_count>4 || (motor_count && !motors))return invalid;float force=0.f;
            for(unsigned j=0;j<motor_count;++j){if(motors[j].count>4)return invalid;
                for(unsigned k=0;k<motors[j].count;++k)force=smax(force,motors[j].stages[k].force);
            }
            float multiplier=maximum_signature_band(p+0x20,10,0,mask);
            result=result+(force*engine_multiplier)*multiplier;
        }
    }
    output=result;return ok;
}
}
