#pragma once
#include "response_math.h"
namespace wt_sensor {
// Current ordinary scalar sinf146c6fc60 and cosf146c70360, finite |x|<=8.
// This bounded domain covers radar antenna/ground angles; larger arguments
// require the native large-reduction path and return dependency, not host trig.
// Constants are double bit patterns from1476b9650..96b0 and1476bdb10..db58
// (the sinf table contains equivalent copies). Both native dispatches retained.
inline double radar_trig_polynomial(double x,bool cosine,bool fused){
    double z=x*x,z2=z*z;
    if(cosine){
        double c1=dvalue(0x3fa5555555555555ull),c2=dvalue(0xbf56c16c16c16c16ull),c3=dvalue(0x3efa01a01a01a019ull),c4=dvalue(0xbe927e4fb7789f5cull);
        double base=1.-.5*z;
        if(fused){double p=__builtin_fma(c4,z,c3);p=__builtin_fma(p,z,c2);p=__builtin_fma(p,z,c1);return __builtin_fma(p,z2,base);}
        return base+((c4*z+c3)*z2+(c2*z+c1))*z2;
    }
    double c0=dvalue(0xbfc5555555555555ull),c1=dvalue(0x3f81111111111111ull),c2=dvalue(0xbf2a01a01a01a01aull),c3=dvalue(0x3ec71de3a556c734ull);
    if(fused){double p=__builtin_fma(c3,z,c2);p=__builtin_fma(p,z,c1);p=__builtin_fma(p,z,c0);return __builtin_fma(p,x*z,x);}
    return x+((c3*z+c2)*z2+(c1*z+c0))*(x*z);
}
inline bool radar_scalar_trig(float input,bool cosine,bool fused,float& output){
    float absolute=magnitude(input);if(!(absolute<=8.f))return false;double x=input,a=absolute;
    constexpr double quarter_pi=0.7853981633974483;double value;
    if(a<=quarter_pi){
        if(!cosine && a<.0001220703125){output=input;return true;}
        if(!cosine && a<.0078125){value=fused?__builtin_fma(-((x*x)*x),dvalue(0x3fc5555555555555ull),x):x-((x*x)*x)*dvalue(0x3fc5555555555555ull);}
        else if(cosine && fused && a<.0001220703125)value=1.;
        else if(cosine && fused && a<.0078125)value=__builtin_fma(-(.5*x),x,1.);
        else value=radar_trig_polynomial(x,cosine,fused);
        output=float(value);return true;
    }
    double inverse=dvalue(0x3fe45f306dc9c883ull),high=dvalue(0x3ff921fb54400000ull),tail=dvalue(0x3dd0b4611a626331ull);
    unsigned quadrant=unsigned(fused?__builtin_fma(a,inverse,.5):a*inverse+.5);
    double part=fused?__builtin_fma(-double(quadrant),high,a):a-high*double(quadrant),small=tail*double(quadrant),reduced=part-small;
    unsigned exponent=unsigned((dbits(reduced)>>52)&2047);
    if(!fused && int((dbits(a)>>52)&2047)-int(exponent)>15){
        double old=part,correction=dvalue(0x3dd0b4611a600000ull)*double(quadrant);part=part-correction;
        double error=(old-part)-correction;small=dvalue(0x3ba3198a2e037073ull)*double(quadrant)-error;reduced=part-small;
    }
    bool use_cosine=bool(quadrant&1)!=cosine;
    if(!fused && exponent<0x3f2){
        if(exponent<=0x3de)value=use_cosine?1.:reduced;
        else if(use_cosine)value=1.-(reduced*reduced)*.5;
        else value=reduced-((dvalue(0x3fc5555555555555ull)*reduced)*(reduced*reduced));
    }else value=radar_trig_polynomial(reduced,use_cosine,fused);
    bool negative=cosine?bool((quadrant+1)&2):(bool((quadrant>>1)&1)!=(input<0.f));
    output=float(negative?-value:value);return true;
}
}
