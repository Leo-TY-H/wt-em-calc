#pragma once
#include "response_math.h"
namespace wt_sensor {
//146c70e80..146c714f2, ordinary finite angle path. Current launch angles are
// inside this range. Huge-angle reduction and exceptional math-error services
// are not silently replaced by the platform library.
inline unsigned ir_launch_tangent(float input,bool fused,float& output){
    double x=double(input),a=__builtin_fabs(x);
    if(!(a<dvalue(0x4160000000000000ull)))return 2; //1476b9848 SSE reduction cutoff
    const double quarter=dvalue(0x3fe921fb54442d18ull); //1476b9898
    if(a<=quarter && a<dvalue(0x3f20000000000000ull)){
        if(a<dvalue(0x3e40000000000000ull)){output=input;return 0;}
        double cubic=(x*x)*x;
        output=float(fused?__builtin_fma(cubic,dvalue(0x3fd5555555555555ull),x):cubic*dvalue(0x3fd5555555555555ull)+x);return 0;
    }
    bool reduced=a>quarter;unsigned quadrant=0;
    if(reduced){
        double scaled=fused?__builtin_fma(dvalue(0x3fe45f306dc9c883ull),a,.5):dvalue(0x3fe45f306dc9c883ull)*a+.5;
        int n=int(scaled);quadrant=unsigned(n)&3;
        double first=fused?__builtin_fma(-double(n),dvalue(0x3ff921fb54400000ull),a):a-double(n)*dvalue(0x3ff921fb54400000ull);
        x=first-double(n)*dvalue(0x3dd0b4611a626331ull); //1476b9878/9880
    }
    double square=x*x;
    double numerator=fused?__builtin_fma(dvalue(0xbf919dba6efd6aadull),square,dvalue(0x3fd8a8b0da56cb17ull)):
        dvalue(0xbf919dba6efd6aadull)*square+dvalue(0x3fd8a8b0da56cb17ull);
    double denominator=fused?__builtin_fma(dvalue(0x3f92e29003c692d9ull),square,dvalue(0xbfe07266d7b3511bull)):
        dvalue(0x3f92e29003c692d9ull)*square+dvalue(0xbfe07266d7b3511bull);
    denominator=fused?__builtin_fma(denominator,square,dvalue(0x3ff27e84a3e73a2eull)):denominator*square+dvalue(0x3ff27e84a3e73a2eull);
    double ratio=numerator/denominator,cubic=square*x;
    double result=fused?__builtin_fma(cubic,ratio,x):x+cubic*ratio;
    if(reduced){if(quadrant&1)result=-1./result;
        unsigned long long bits;__builtin_memcpy(&bits,&result,8);bits^=static_cast<unsigned long long>(fbits(input)&0x80000000u)<<32;result=dvalue(bits);}
    output=float(result);return 0;
}
struct IrLaunchAngularDispatch {bool fused;};
inline unsigned ir_launch_tangent_service(void* context,float input,float& output){
    if(!context)return 2;return ir_launch_tangent(input,static_cast<IrLaunchAngularDispatch*>(context)->fused,output);
}
}
