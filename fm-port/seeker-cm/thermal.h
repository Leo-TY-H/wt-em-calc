#pragma once
#include "signature.h"
#include "power_tables.h"
namespace wt_sensor {
// Current native curve rows contain height, inverse next spacing, multiplier.
struct ThermalRow { float height, inverse_spacing, multiplier; };
struct ThermalSettings { float height, height_cap, sea_temperature, ratio_scale, exponent; };
static unsigned long long dbits(double v){unsigned long long b;__builtin_memcpy(&b,&v,8);return b;}
static double dvalue(unsigned long long b){double v;__builtin_memcpy(&v,&b,8);return v;}
// 146c6e9a0 SSE branch. Finite positive normal base, normal exponent or 0/1.
// Exceptional library calls, AVX/FMA dispatch and FP flags remain separate.
static bool game_power(float base,float exponent,float& out,bool fused){
    if(exponent==0.f){out=1.f;return true;}
    if(exponent==1.f){out=base;return true;}
    if(!(base>=0x1p-126f && base<=0x1.fffffep127f))return false;
    if(!((exponent>=0x1p-126f && exponent<=0x1.fffffep127f)||(exponent<=-0x1p-126f && exponent>=-0x1.fffffep127f)))return false;
    double delta=double(base)-1.,logv;bool near_one=delta>-.0625 && delta<.0625;
    if(delta>-.0625 && delta<.0625){
        double ratio=delta/(delta+2.),correction=ratio*delta;
        ratio=ratio+ratio;double squared=ratio*ratio;
        double low=squared*.012500000003771751+.08333333333333179;
        double high=squared*.0004348877777076146+.0022321399879194482;
        double cube=ratio*squared,seventh=(squared*squared)*cube;
        logv=delta+((cube*low+seventh*high)-correction);
    }else{
        auto bits=dbits(double(base)),mantissa=bits&0x000fffffffffffffull;
        unsigned index=unsigned((mantissa>>44)+((mantissa>>43)&1));
        double rounded=dvalue((static_cast<unsigned long long>(index)|0x3fe00ull)<<44);
        double reduced=(rounded-dvalue(mantissa|0x3fe0000000000000ull))*reciprocal[index];
        double polynomial=fused ? reduced*__builtin_fma(__builtin_fma(1./3.,reduced,.5),reduced,1.) : (reduced*reduced)*((1./3.)*reduced+.5)+reduced;
        logv=double(int(bits>>52)-1023)*.6931471805599453;
        logv=(logv+logarithm[index])-polynomial;
    }
    double product=double(exponent)*logv;
    if(!(product<=88.72283935546875 && product> -103.2789306640625))return false;
    double scaled=product*92.33248261689366;
    int n=int(scaled);double fraction=scaled-double(n);
    if(fraction>.5 || (fraction==.5 && (n&1)))++n;
    if(fraction<-.5 || (fraction==-.5 && (n&1)))--n;
    // Native AVX near-one path jumps into the SSE exponentiation tail.
    bool use_fma=fused && !near_one;
    double reduced=use_fma?__builtin_fma(-double(n),.010830424696249145,product):product-double(n)*.010830424696249145;
    double polynomial=use_fma?reduced*__builtin_fma(__builtin_fma(1./6.,reduced,.5),reduced,1.):(reduced*reduced)*((1./6.)*reduced+.5)+reduced;
    double table=exponential[unsigned(n)&63];
    double value=use_fma?__builtin_fma(polynomial,table,table):polynomial*table+table;
    int quotient=n/64;if(n<0 && n%64)--quotient;
    value=dvalue(dbits(value)+(static_cast<unsigned long long>(quotient)<<52));
    out=float(value);return true;
}
static bool game_power_sse(float base,float exponent,float& out){return game_power(base,exponent,out,false);}
// 143882601..6e1, 143882903..966, 143882a40..ae1.
// Rows and globals are supplied native state. No altitude curve is invented.
static bool thermal_factor(const ThermalSettings& s,const float* velocity,
                           const ThermalRow* rows,unsigned count,float& out,bool fused){
    float h=s.height_cap<s.height?s.height_cap:s.height;
    float t=3.9730601514748866e-18f*h + -5.711039686951899e-14f;
    t=t*h+2.1806899341836328e-10f;t=t*h+-2.277120074722916e-5f;
    t=(t*h+1.f)*s.sea_temperature;
    float sound=__builtin_sqrtf(t)*20.100000381469727f;
    float speed2=velocity[2]*velocity[2]+(velocity[1]*velocity[1]+velocity[0]*velocity[0]);
    float ratio=speed2*.17000000178813934f/(sound*sound)+1.f;
    float base=(ratio*t)*s.ratio_scale, emission;
    if(!game_power(base,s.exponent,emission,fused))return false;
    float curve=0.f;
    if(count){
        if(!rows)return false;
        if(count==1 || s.height<=rows[0].height)curve=rows[0].multiplier;
        else if(s.height>=rows[count-1].height)curve=rows[count-1].multiplier;
        else{
            unsigned lo=0,hi=count;
            while(lo<hi){unsigned mid=lo+(hi-lo)/2;if(s.height<=rows[mid].height)hi=mid;else lo=mid+1;}
            if(lo==0 || lo>=count)return false;
            float f=(s.height-rows[lo-1].height)*rows[lo-1].inverse_spacing;
            curve=(rows[lo].multiplier-rows[lo-1].multiplier)*f+rows[lo-1].multiplier;
        }
    }
    out=emission*curve;return true;
}
static bool thermal_factor_sse(const ThermalSettings& s,const float* velocity,const ThermalRow* rows,unsigned count,float& out){return thermal_factor(s,velocity,rows,count,out,false);}
}
