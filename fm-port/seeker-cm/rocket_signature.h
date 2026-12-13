#pragma once
#include "signature.h"
#include "response_math.h"
namespace wt_sensor {
inline float signature_float(const unsigned char* p){float v;__builtin_memcpy(&v,p,4);return v;}
inline unsigned signature_word(const unsigned char* p){unsigned v;__builtin_memcpy(&v,p,4);return v;}
inline void signature_store(Record& r,unsigned offset,float v){__builtin_memcpy(r.bytes+offset,&v,4);}
inline void signature_store_word(Record& r,unsigned offset,unsigned v){__builtin_memcpy(r.bytes+offset,&v,4);}
// Complete numerical merge in 141415b1f..141415dd4. Stronger extra record owns
// +38; all twelve vector/extent fields are weighted; masks are unioned.
inline void merge_projectile_signature(Record& result,const Record& extra){
    float add=signature_float(extra.bytes);
    if(0.f>=add)return;
    float old=signature_float(result.bytes),weighted[12];
    for(unsigned j=0;j<12;++j)weighted[j]=signature_float(result.bytes+4+j*4)*old;
    float incoming[12];
    for(unsigned j=0;j<12;++j)incoming[j]=signature_float(extra.bytes+4+j*4)*add;
    if(add>old)signature_store_word(result,56,signature_word(extra.bytes+56));
    float total=old+add;
    for(unsigned j=0;j<12;++j)incoming[j]=incoming[j]+weighted[j];
    signature_store(result,0,total);
    signature_store_word(result,52,signature_word(result.bytes+52)|signature_word(extra.bytes+52));
    float inverse=magnitude(total)>4.e-19f?1.f/total:0.f;
    for(unsigned j=0;j<12;++j)signature_store(result,4+j*4,incoming[j]*inverse);
}
// 1438831aa..143883274. Preserve the fall branch and MAXSS operand order.
inline float motor_signature_envelope(const unsigned char* p,float age){
    float start=signature_float(p),rise=signature_float(p+4),fall=signature_float(p+8),end=signature_float(p+12);
    if(age<start)return 0.f;
    if(age<rise){float width=rise-start;return magnitude(width)>4.e-19f?(age-start)/width:0.f;}
    if(age>end)return 0.f;
    if(age<=fall)return 1.f;
    float width=end-fall,value=(fall-age)/width+1.f;
    return magnitude(width)>4.e-19f?value:1.f;
}
// Complete 143883000 wrapper around the common signature provider. Services
// provide the already-implemented common/thermal query and native motor force.
// Failure propagates without publishing a partial source record.
template<class Services> inline Result rocket_motor_signature(const unsigned char* properties,
        const Query& q,unsigned default_engine_mask,float engine_multiplier,Record& output,Services& services){
    Record result;Result status=services.common(properties,q,result);if(status!=ok)return status;
    if(q.family==4){
        unsigned mask=signature_word(properties+0x338);
        if(!mask)mask=default_engine_mask;
        mask|=signature_word(properties+0x138);
        if(mask&q.mask){
            float force;
            if(!services.motor_force(force))return invalid;
            float emission=engine_multiplier*force,envelope=0.f;
            if(q.age>=0.f){
                for(unsigned j=0;j<10;++j)if(mask&(1u<<j)){
                    const auto* band=properties+0x20+28*j;
                    float value=motor_signature_envelope(band+12,q.age)*signature_float(band);
                    envelope=envelope>value?envelope:value;
                }
            }
            signature_store_word(result,52,signature_word(result.bytes+52)|mask);
            signature_store(result,0,emission*envelope+signature_float(result.bytes));
        }
    }
    output=result;return ok;
}
struct RocketSignatureState {
    float launch_time,cloud_radius,extra_emission;
    unsigned char flag14b,property8e,selected_emitter_flag,property11c,band_c8;
    bool attachment_present;
};
// Current unguided Rocket vtable +160, 1414158e0..141415e47. The selected
// emitter flag is property[bc + 2*(world35 xor 1)], resolved without naming the
// unknown world flag. Child and optional attached-source calls retain order.
template<class Services> inline Result rocket_signature(const unsigned char* properties,
        Query query,float now,const RocketSignatureState& state,Record& output,Services& services){
    Record result{};unsigned family_bit=1u<<(query.family&31);
    query.age=now-state.launch_time;query.radius=state.cloud_radius;
    query.include_own=(state.flag14b&state.property8e)^1;
    if(family_bit&0x1a){
        Result status=services.motor_signature(properties,query,result);if(status!=ok)return status;
        if(query.family==4 && state.selected_emitter_flag==1 && !state.property11c && query.incoming[0]<0.f){
            unsigned mask=1u<<(state.band_c8&31);
            if(mask&query.mask){
                // 1472e6730 is the same binary normalization used by the loader.
                float emission=state.extra_emission*24034.501953125f;
                signature_store(result,0,emission+signature_float(result.bytes));
                signature_store_word(result,52,signature_word(result.bytes+52)|mask);
            }
        }
    }else for(unsigned j=0;j<3;++j)signature_store(result,4+4*j,-query.incoming[j]);
    if((query.family==4 || (family_bit&0x94)) && state.attachment_present){
        Record extra;Result status=services.attached_signature(query,now,extra);if(status!=ok)return status;
        merge_projectile_signature(result,extra);
    }
    output=result;return ok;
}
}
