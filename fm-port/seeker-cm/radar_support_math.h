#pragma once
#include "response_math.h"
namespace wt_sensor {
// 146c70a4c..146c70c8d, ordinary finite float operands and nonzero divisor.
// The original widens to double and reduces in powers of 2^24, with truncating
// int32 quotients at each step. No host fmod/remainder is substituted.
inline bool radar_fmod(float input,float divisor,float& output){
    if(!(magnitude(input)<=0x1.fffffep127f && magnitude(divisor)<=0x1.fffffep127f) || divisor==0.f)return false;
    if(input==0.f){output=input;return true;}
    double value=double(magnitude(input)),denominator=double(magnitude(divisor));
    if(value==denominator){output=fvalue(fbits(input)&0x80000000u);return true;}
    if(value<denominator){output=input;return true;}
    int difference=int(dbits(value)>>52)-int(dbits(denominator)>>52);
    if(difference>0){
        int count=difference/24;
        double scale=dvalue(static_cast<unsigned long long>(count*24+1023)<<52);
        denominator=scale*denominator;
        for(int n=0;n<count;++n){
            int quotient=static_cast<int>(value/denominator);
            double part=double(quotient)*denominator;
            denominator=denominator*dvalue(0x3e70000000000000ull);
            value=value-part;
        }
    }
    int quotient=static_cast<int>(value/denominator);value=value-double(quotient)*denominator;
    if(input<0.f)value=dvalue(dbits(value)^0x8000000000000000ull);
    output=float(value);return true;
}
}
