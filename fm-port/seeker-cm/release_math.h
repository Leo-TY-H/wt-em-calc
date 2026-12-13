#pragma once
#include "response_math.h"
namespace wt_sensor {
// 146c6fc60..146c70356, ordinary finite |x|<=8 domain needed by the
// dispersion kernel. Original constant bits are from 1476b95xx / 1476bdbxx.
// Unsupported inputs leave output unchanged; no host sin or fitted polynomial.
inline bool release_sine(float input,bool fused,float& output){
    double a=double(input),absolute=double(magnitude(input));
    if(!(absolute<=8.0))return false;
    if(absolute<0.0001220703125){output=input;return true;}
    const double s0=dvalue(0xbfc5555555555555ull),s1=dvalue(0x3f81111111111111ull);
    const double s2=dvalue(0xbf2a01a01a01a01aull),s3=dvalue(0x3ec71de3a556c734ull);
    const double c1=dvalue(0x3fa5555555555555ull),c2=dvalue(0xbf56c16c16c16c16ull);
    const double c3=dvalue(0x3efa01a01a01a019ull),c4=dvalue(0xbe927e4fb7789f5cull);
    unsigned quadrant=0;bool reduced=absolute>dvalue(0x3fe921fb54442d18ull);
    unsigned initial_reduced_exponent=0;
    if(reduced){
        double scaled=fused?__builtin_fma(absolute,dvalue(0x3fe45f306dc9c883ull),.5):absolute*dvalue(0x3fe45f306dc9c883ull)+.5;
        quadrant=unsigned(scaled);double n=double(quadrant);
        double high=fused?__builtin_fma(-n,dvalue(0x3ff921fb54400000ull),absolute):absolute-n*dvalue(0x3ff921fb54400000ull);
        double tail=n*dvalue(0x3dd0b4611a626331ull);a=high-tail;
        initial_reduced_exponent=unsigned((dbits(a)&0x7fffffffffffffffull)>>52);
        if(!fused && int(dbits(absolute)>>52)-int(initial_reduced_exponent)>15){
            double previous=high,part=n*dvalue(0x3dd0b4611a600000ull);
            high=previous-part;tail=n*dvalue(0x3ba3198a2e037073ull)-((previous-high)-part);a=high-tail;
        }
    }
    double square=a*a,value;
    if(!reduced && absolute<0.0078125){
        double cube=square*a;
        value=fused?__builtin_fma(-cube,dvalue(0x3fc5555555555555ull),a):a-cube*dvalue(0x3fc5555555555555ull);
    }else if(reduced && !fused && initial_reduced_exponent<0x3f2){
        if(initial_reduced_exponent<=0x3de)value=(quadrant&1)?1.0:a;
        else if(quadrant&1)value=1.0-square*.5;
        else value=a-(dvalue(0x3fc5555555555555ull)*a)*square;
    }else if(!(quadrant&1)){
        if(fused){
            double p=__builtin_fma(square,s3,s2);p=__builtin_fma(p,square,s1);p=__builtin_fma(p,square,s0);
            value=__builtin_fma(p,a*square,a);
        }else{
            double p=(s3*square+s2)*(square*square)+(s1*square+s0);
            value=a+p*(a*square);
        }
    }else{
        if(fused){
            double base=__builtin_fma(square,-.5,1.0),p=__builtin_fma(square,c4,c3);
            p=__builtin_fma(p,square,c2);p=__builtin_fma(p,square,c1);
            value=__builtin_fma(p,square*square,base);
        }else{
            double p=(c4*square+c3)*(square*square)+(c2*square+c1);
            value=(-.5*square+1.0)+p*(square*square);
        }
    }
    if(reduced && (bool(quadrant&2)!=bool(fbits(input)&0x80000000u))){
        if(fused)value=dvalue(dbits(value)^0x8000000000000000ull);else value=0.0-value;
    }
    output=float(value);return true;
}
// 1437d96e8..1437d97f2. This reduction uses the full phase, unlike the
// boresight half-angle helper. Phase is the native generated range [0,2*pi).
inline void release_phase_trig(float phase,float& sine,float& cosine){
    float bias=fvalue((fbits(phase)&0x80000000u)|0x3f000000u);
    int quadrant=int(phase*.6366197466850281f+bias);
    float r=float(quadrant)*-1.5707963705062866f+phase,square=r*r;
    cosine=((-.0013602249091491103f*square+.04165669530630112f)*square+-.4999990165233612f)*square+1.f;
    sine=((-.0001950727018993348f*square+.00833207555115223f)*square+-.16666652262210846f)*(square*r)+r;
    if(quadrant&1){float v=sine;sine=cosine;cosine=v;}
    if(quadrant&2)sine=-sine;if((quadrant+1)&2)cosine=-cosine;
}
}
