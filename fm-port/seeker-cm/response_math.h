#pragma once
#include "thermal.h"
namespace wt_sensor {
inline u32 fbits(float x){u32 b;__builtin_memcpy(&b,&x,4);return b;}
inline float fvalue(u32 x){float v;__builtin_memcpy(&v,&x,4);return v;}
inline float magnitude(float x){return fvalue(fbits(x)&0x7fffffffu);}
inline float smin(float a,float b){return a<b?a:b;}
inline float smax(float a,float b){return a>b?a:b;}
// 146c2f9a0. Ordinary finite expf results, with the native overflow/underflow values.
inline float response_exp(float x,bool fused){
    double scaled=double(x)*92.33248261689366;
    if(scaled>=8192.)return fvalue(0x7f800000);
    if(scaled< -9600.)return 0.f;
    int n=int(scaled);double fraction=scaled-double(n);
    if(fraction>.5 || (fraction==.5 && (n&1)))++n;
    if(fraction<-.5 || (fraction==-.5 && (n&1)))--n;
    unsigned index=unsigned(n)&63;int power=(n-int(index))/64;
    double r=fused?__builtin_fma(-double(n),.010830424696249145,double(x)):double(x)-.010830424696249145*double(n);
    double polynomial=fused?__builtin_fma(r*r,__builtin_fma(1./6.,r,.5),r):(r*r)*((1./6.)*r+.5)+r;
    double table=exponential[index];double v=fused?__builtin_fma(polynomial,table,table):polynomial*table+table;
    return float(v*dvalue(static_cast<unsigned long long>(power+1023)<<52));
}
// 146c70c90, finite |x|<=1, preserving polynomial constants as exact bit patterns.
inline float response_asin(float x){
    u32 bits=fbits(x),exponent=(bits>>23)&255;
    if(exponent<0x71)return x;
    if(x==1.f)return fvalue(0x3fc90fdb);if(x==-1.f)return fvalue(0xbfc90fdb);
    float a=magnitude(x),z,root=0.f;
    if(exponent>=0x7e){z=(1.f-a)*.5f;root=__builtin_sqrtf(z);a=root;}else z=a*a;
    float polynomial=fvalue(0xbc5b3fe1)-z*fvalue(0x3b81ce6b);
    polynomial=polynomial*z-fvalue(0x3d678bdd);polynomial=polynomial*z+fvalue(0x3e3c94dc);
    float ratio=(polynomial*z)/(fvalue(0x3f8d6fa5)-z*fvalue(0x3f561f0d)),v;
    if(exponent<0x7e)v=ratio*a+a;
    else{
        float high=fvalue(fbits(root)&0xffff0000u),correction=(z-high*high)/(high+root);
        float term=(root+root)*ratio-(fvalue(0x33a22168)+( - (correction+correction)));
        v=fvalue(0x3f490fda)-(term-(fvalue(0x3f490fda)-high*2.f));
    }
    return fvalue(fbits(v)^(bits&0x80000000u));
}
}
