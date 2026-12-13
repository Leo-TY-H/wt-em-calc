#include "signature.h"
#include "thermal.h"
namespace wt_sensor {
static float load(const unsigned char* p) { float v; __builtin_memcpy(&v,p,4); return v; }
static u32 word(const unsigned char* p) { u32 v; __builtin_memcpy(&v,p,4); return v; }
static void put(Record& r, unsigned n, float v) { __builtin_memcpy(r.bytes+n,&v,4); }
static float absolute(float v) { u32 b; __builtin_memcpy(&b,&v,4); b &= 0x7fffffff; __builtin_memcpy(&v,&b,4); return v; }
static bool finite(float v) { return absolute(v) <= 0x1.fffffep127f; }
static float maximum(float a, float b) { return a > b ? a : b; } // MAXSS second on ties
static float minimum(float a, float b) { return a < b ? a : b; }
static float envelope(const unsigned char* p, float age) {
    // 143882880..8fe / 143881d0e..d9c. Do not algebraically rewrite the fall.
    float start=load(p), rise=load(p+4), fall=load(p+8), end=load(p+12);
    constexpr float epsilon=4.e-19f; // float32 constant at 1472a9270
    if (age < start) return 0.0f;
    if (age < rise) { float width=rise-start; return absolute(width)>epsilon ? (age-start)/width : 0.0f; }
    if (age > end) return 0.0f;
    if (age <= fall) return 1.0f;
    float width=end-fall;
    return absolute(width)>epsilon ? 1.0f+(fall-age)/width : 1.0f;
}
static float band_max(const unsigned char* bands, unsigned count, unsigned slot, u32 mask, float age) {
    float result=0.0f;
    if (age < 0.0f) return result;
    for (unsigned i=0;i<count;++i) if (mask & (1u<<i)) {
        const auto* b=bands+i*28;
        float value=envelope(b+12,age)*load(b+slot);
        result=maximum(result,value);
    }
    return result;
}
static Result signature_impl(const unsigned char* p, const Query& q, Record& out,float thermal,bool available) {
    if (!p || (q.family!=1 && q.family!=3 && q.family!=4) || q.include_own>1 || q.thermal_enabled>1) return invalid;
    // Validate by fields: avoid aliasing the integer masks as floats.
    if (!finite(q.age)||!finite(q.source_scale)||!finite(q.radius)) return invalid;
    for (float v:q.incoming) if (!finite(v)) return invalid;
    for (float v:q.geometry) if (!finite(v)) return invalid;
    for (float v:q.velocity) if (!finite(v)) return invalid;
    const float settings[]={q.visual_emission,q.infrared_emission,q.radar_positive,q.radar_side,q.radar_negative,q.cloud_cap,q.doppler_multiplier};
    for (float v:settings) if (!finite(v)) return invalid;
    const unsigned bases[]={0u,32u,316u};
    for (unsigned base: bases) {
        unsigned count=base==0?1:(base==32?10:18);
        for(unsigned i=0;i<count*7;++i) if (!finite(load(p+base+i*4))) return invalid;
    }
    if (!finite(load(p+0x344))) return invalid;
    u32 ir_union=word(p+0x138)|q.infrared_mask;
    if(q.family==4 && (ir_union&q.mask) && q.thermal_enabled && !available) return thermal_dependency;
    Record r{};
    for(unsigned i=0;i<3;++i) put(r,4+4*i,-q.incoming[i]);
    float x=absolute(q.incoming[0]), transverse=absolute(q.incoming[2])+absolute(q.incoming[1]);
    float a=q.geometry[0]*transverse + q.geometry[1]*x;
    float b=q.geometry[1]*transverse + x*q.geometry[0];
    put(r,32,a); put(r,36,b); put(r,40,b);
    float signal=0.0f; u32 selected=0;
    if(q.family==4) {
        signal=band_max(p+0x20,10,4,q.mask,q.age);
        if(ir_union&q.mask) {
            float multiplier=band_max(p+0x20,10,0,ir_union,q.age);
            float brightness=q.infrared_emission*multiplier;
            float extra=q.geometry[0]*q.geometry[1];
            extra=extra*(q.thermal_enabled?thermal:1.0f);
            extra=extra*brightness;
            signal=extra+signal; selected=ir_union;
        }
    } else if(q.family==3) {
        if(q.age>=0.0f && (q.mask&1)) signal=maximum(envelope(p+12,q.age)*load(p+4),0.0f);
        u32 combined=word(p+0x1c)|q.visual_mask;
        if(combined&q.mask) {
            float multiplier=0.0f;
            if(q.age>=0.0f && (combined&1)) multiplier=maximum(envelope(p+12,q.age)*load(p),0.0f);
            float brightness=q.visual_emission*multiplier;
            float extra=q.geometry[0]*q.geometry[1];
            extra=extra*brightness;
            signal=extra+signal; selected=combined;
        }
    } else {
        // 143881b20: independent maxima, 18 bands; no product across bands.
        float multiplier=band_max(p+0x13c,18,0,q.mask,q.age);
        float emission=band_max(p+0x13c,18,4,q.mask,q.age);
        float own=band_max(p+0x13c,18,8,q.mask,q.age);
        selected=q.mask&0x3ffffu; signal=emission*q.source_scale;
        u32 combined=word(p+0x334)|q.radar_mask;
        if(combined&q.mask) {
            float direction=q.incoming[0], aspect;
            if(direction>0.0f) aspect=direction>=1.0f?q.radar_positive:(q.radar_positive-q.radar_side)*direction+q.radar_side;
            else if(direction<=-1.0f) aspect=q.radar_negative;
            else if(direction>=0.0f) aspect=q.radar_side;
            else aspect=q.radar_negative+(direction+1.0f)*(q.radar_side-q.radar_negative);
            float reflected=aspect*load(p+0x344); // precomputed loaded body RCS
            if(p[0x33c]==1) {
                float capped=minimum(q.cloud_cap,q.radius);
                reflected=maximum(reflected,capped*capped);
                put(r,32,q.radius); put(r,36,q.radius); put(r,40,q.radius);
                float speed2=q.velocity[2]*q.velocity[2]+(q.velocity[1]*q.velocity[1]+q.velocity[0]*q.velocity[0]);
                put(r,48,__builtin_sqrtf(speed2)*q.doppler_multiplier);
            }
            reflected=reflected*q.source_scale; reflected=reflected*multiplier;
            signal=signal+reflected; selected|=combined;
        }
        if(q.include_own) signal=signal+own;
    }
    put(r,0,signal); __builtin_memcpy(r.bytes+52,&selected,4); out=r; return ok;
}
Result signature(const unsigned char* p,const Query& q,Record& out){return signature_impl(p,q,out,1.f,false);}
Result signature_thermal_sse(const unsigned char* p,const Query& q,const ThermalSettings& s,
                            const ThermalRow* rows,unsigned count,Record& out){
    if(!p)return invalid;
    float factor=1.f;
    if(q.family==4 && ((word(p+0x138)|q.infrared_mask)&q.mask) && q.thermal_enabled){
        if(!thermal_factor_sse(s,q.velocity,rows,count,factor))return thermal_dependency;
    }
    return signature_impl(p,q,out,factor,true);
}
Result signature_thermal_avx(const unsigned char* p,const Query& q,const ThermalSettings& s,
                            const ThermalRow* rows,unsigned count,Record& out){
    if(!p)return invalid;
    float factor=1.f;
    if(q.family==4 && ((word(p+0x138)|q.infrared_mask)&q.mask) && q.thermal_enabled){
        if(!thermal_factor(s,q.velocity,rows,count,factor,true))return thermal_dependency;
    }
    return signature_impl(p,q,out,factor,true);
}
}
static unsigned char properties[0x348];
static wt_sensor::Query query;
static wt_sensor::Record record;
extern "C" unsigned char* wt_signature_properties(){return properties;}
extern "C" wt_sensor::Query* wt_signature_query(){return &query;}
extern "C" wt_sensor::Record* wt_signature_record(){return &record;}
extern "C" unsigned int wt_signature_evaluate(){return wt_sensor::signature(properties,query,record);}
