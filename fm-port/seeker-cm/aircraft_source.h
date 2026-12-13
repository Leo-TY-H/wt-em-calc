#pragma once
#include "aircraft_signature.h"
#include "engine_observation.h"
#include "optical_candidate.h"
namespace wt_sensor {
struct AircraftUnitSignatureState {
    float aspect[12],field5b38,field1be0;
    unsigned metadata1690,entity88,flags90;
    unsigned short fieldf90,kind8c;
    unsigned char field1be8,bay_flag7da7;
    float bay_fraction2b64;
    bool weapons_present;unsigned weapon_count;
    int count4fa0;const float* samples53e4;const float* samples5148;
};
struct AircraftUnitSignatureGlobals {
    unsigned body_radar_mask,engine_ir_mask,body_ir_mask,visual_mask;
    float weapon_aspect[3],fire_cap070,fire_brightness074,engine_fire_brightness0cc;
    bool fused;
};
enum class AircraftSourceResult {ok,dependency,power_domain};
// Original loops use two four-lane accumulators and leave 1..8 scalar terms.
// The input pointers address the first selected field in native stride-3 and
// stride-7 arrays; unused neighbouring fields are not interpreted here.
inline float aircraft_source_sum(const float* samples,int count,unsigned stride){
    if(count<1)return 0.f;
    unsigned head=0;float result=0.f;
    if(count>=9){
        unsigned tail=unsigned(count)&7u;if(!tail)tail=8;
        head=unsigned(count)-tail;float a[4]={},b[4]={};
        for(unsigned n=0;n<head;n+=8)for(unsigned j=0;j<4;++j){
            a[j]=a[j]+samples[(n+j)*stride];b[j]=b[j]+samples[(n+j+4)*stride];
        }
        for(unsigned j=0;j<4;++j)b[j]=b[j]+a[j];
        result=(b[3]+b[1])+(b[2]+b[0]);
    }
    for(unsigned n=head;n<unsigned(count);++n)result=result+samples[n*stride];
    return result;
}
inline int aircraft_source_trunc(float value){
    if(value>=-2147483648.f && value<2147483648.f)return static_cast<int>(value);
    unsigned bits=0x80000000u;int result;__builtin_memcpy(&result,&bits,4);return result;
}
inline float aircraft_source_field(const Record& r,unsigned offset){float v;__builtin_memcpy(&v,r.bytes+offset,4);return v;}
inline unsigned aircraft_source_word(const Record& r,unsigned offset){unsigned v;__builtin_memcpy(&v,r.bytes+offset,4);return v;}
inline void aircraft_source_store(Record& r,unsigned offset,float v){__builtin_memcpy(r.bytes+offset,&v,4);}
inline void aircraft_source_store_word(Record& r,unsigned offset,unsigned v){__builtin_memcpy(r.bytes+offset,&v,4);}
// 140e5ce70..140e5dd5a. Services preserve native order:
// observation(observer_index, EngineObservation&), bounds(-1, six floats),
// body_signature(aspect, observed, origin, request, Record&), then optional
// weapon_present/weapon_flag158/weapon_rcs258 and three weighted contributions.
// Contributions correspond to 1430fd120,1430f8260,140e5dd60 in that order.
// Forward their actual output bytes unchanged: the first two producers weight
// their vector fields; the third has its own producer semantics. The parent
// does not multiply those returned fields by signal a second time.
template<class Services> inline AircraftSourceResult aircraft_unit_signature(
        const AircraftUnitSignatureState& p,const AircraftUnitSignatureGlobals& g,
        unsigned observer_index,CandidateSignatureRequest& request,Record& output,Services& services){
    Record result{};float strength=0.f;
    if((1u<<(request.family&31))&0x5au){
        float aspect[12];for(unsigned j=0;j<12;++j)aspect[j]=p.aspect[j];
        for(unsigned j=1;j<=6;++j)aspect[j]=aspect[j]*p.field5b38;
        EngineObservation observation;float bounds[6],origin[3];
        if(!services.observation(observer_index,observation))return AircraftSourceResult::dependency;
        if(!services.bounds(-1,bounds))return AircraftSourceResult::dependency;
        for(unsigned j=0;j<3;++j)origin[j]=(bounds[j+3]+bounds[j])*.5f;
        if(!services.body_signature(aspect,observation,origin,request,result))return AircraftSourceResult::dependency;
        aircraft_source_store_word(result,56,p.metadata1690);
        if(request.family==1 && (request.mask&g.body_radar_mask)){
            float sum=0.f;
            if(p.weapons_present){
                float hidden_gain=0.f;
                if(p.bay_flag7da7==1){
                    int value=aircraft_source_trunc(p.bay_fraction2b64*255.f);
                    if(value<0)value=0;if(value>255)value=255;
                    hidden_gain=float(value)*.003921568859368563f;
                }
                float aspect_gain=aircraft_aspect(request.incoming[0],g.weapon_aspect);
                for(unsigned j=0;j<p.weapon_count;++j){
                    if(!services.weapon_present(j))continue;
                    float gain=services.weapon_flag158(j)?1.f:hidden_gain;
                    if(!(gain>0.f))continue;
                    float rcs;
                    if(!services.weapon_rcs258(j,aspect_gain,request.source_scale,rcs))return AircraftSourceResult::dependency;
                    sum=sum+rcs*gain;
                }
            }
            aircraft_source_store(result,0,sum+aircraft_source_field(result,0));
        }
        strength=aircraft_source_field(result,0);
        if(p.field1be8){
            float extra=0.f;
            auto contribution=[&](float multiplier,float& value){
                float amount=aircraft_source_sum(p.samples53e4,p.count4fa0,3);
                float capacity=aircraft_source_sum(p.samples5148,p.count4fa0,7);
                float base=g.fire_cap070*capacity;base=base<amount?base:amount;
                float power;
                // Native positive-zero branch of146c6e9a0; other ordinary
                // values use the existing original-library reconstruction.
                if(base==0.f)power=0.f;
                else if(!game_power(base,.6700000166893005f,power,g.fused))return false;
                value=power*multiplier;return true;
            };
            if(request.family==4){
                if((request.mask&g.engine_ir_mask) && !contribution(g.engine_fire_brightness0cc,extra))return AircraftSourceResult::power_domain;
                if(request.mask&g.body_ir_mask){float value;if(!contribution(g.fire_brightness074,value))return AircraftSourceResult::power_domain;extra=extra+value;}
            }else if(request.family==3 && (request.mask&g.visual_mask)){
                if(!contribution(g.fire_brightness074,extra))return AircraftSourceResult::power_domain;
            }
            strength=extra+strength;
        }
        float square=p.field1be0*p.field1be0;
        strength=strength/(square*square);aircraft_source_store(result,0,strength);
    }else for(unsigned j=0;j<3;++j)aircraft_source_store(result,4+4*j,-request.incoming[j]);
    if(p.fieldf90<2 && (p.entity88!=0 || p.kind8c==13) && !(p.flags90&0x1000014u)){
        Record extra[3];
        for(unsigned j=0;j<3;++j)if(!services.auxiliary_signature(j,request,extra[j]))return AircraftSourceResult::dependency;
        float signals[3]={aircraft_source_field(extra[0],0),aircraft_source_field(extra[1],0),aircraft_source_field(extra[2],0)};
        if((signals[1]+signals[0])+signals[2]>0.f){
            float fields[12];for(unsigned j=0;j<12;++j)fields[j]=aircraft_source_field(result,4+4*j)*strength;
            unsigned mask=aircraft_source_word(result,52);
            for(unsigned n=0;n<3;++n){
                if(signals[n]>strength)aircraft_source_store_word(result,56,aircraft_source_word(extra[n],56));
                for(unsigned j=0;j<12;++j)fields[j]=fields[j]+aircraft_source_field(extra[n],4+4*j);
                strength=strength+signals[n];mask|=aircraft_source_word(extra[n],52);
            }
            aircraft_source_store(result,0,strength);aircraft_source_store_word(result,52,mask);
            float reciprocal=magnitude(strength)>4.e-19f?1.f/strength:0.f;
            for(unsigned j=0;j<12;++j)aircraft_source_store(result,4+4*j,fields[j]*reciprocal);
        }
    }
    output=result;return AircraftSourceResult::ok;
}
}
