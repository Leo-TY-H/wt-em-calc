#pragma once
#include "release_math.h"
namespace wt_sensor {
// Current 146c70360..146c7085f, finite |x|<=8. Constants are the binary's
// 1476b9630..1476b9720 and 1476bdb10..1476bdb58, shared with release_sine.
// The exceptional/large-argument library branch is an explicit dependency.
inline bool cm_attachment_cosine(float input,bool fused,float& output){
    double a=double(input),absolute=double(magnitude(input));
    if(!(absolute<=8.0))return false;
    const double s0=dvalue(0xbfc5555555555555ull),s1=dvalue(0x3f81111111111111ull);
    const double s2=dvalue(0xbf2a01a01a01a01aull),s3=dvalue(0x3ec71de3a556c734ull);
    const double c1=dvalue(0x3fa5555555555555ull),c2=dvalue(0xbf56c16c16c16c16ull);
    const double c3=dvalue(0x3efa01a01a01a019ull),c4=dvalue(0xbe927e4fb7789f5cull);
    unsigned quadrant=0,initial_reduced_exponent=0;
    bool reduced=absolute>dvalue(0x3fe921fb54442d18ull);
    if(fused && !reduced && absolute<.0001220703125){output=1.f;return true;}
    if(fused && !reduced && absolute<.0078125){output=float(__builtin_fma(-(a*.5),a,1.));return true;}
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
    if(reduced && !fused && initial_reduced_exponent<0x3f2){
        if(initial_reduced_exponent<=0x3de)value=(quadrant&1)?a:1.;
        else if(quadrant&1)value=a-(dvalue(0x3fc5555555555555ull)*a)*square;
        else value=1.-square*.5;
    }else if(quadrant&1){
        if(fused){double p=__builtin_fma(square,s3,s2);p=__builtin_fma(p,square,s1);p=__builtin_fma(p,square,s0);value=__builtin_fma(p,a*square,a);}
        else{double p=(s3*square+s2)*(square*square)+(s1*square+s0);value=a+p*(a*square);}
    }else{
        if(fused){double base=1.-square*.5,p=__builtin_fma(square,c4,c3);p=__builtin_fma(p,square,c2);p=__builtin_fma(p,square,c1);value=__builtin_fma(p,square*square,base);}
        else{double p=(c4*square+c3)*(square*square)+(c2*square+c1);value=(-.5*square+1.)+p*(square*square);}
    }
    if((quadrant+1)&2){if(fused)value=dvalue(dbits(value)^0x8000000000000000ull);else value=0.-value;}
    output=float(value);return true;
}
}
