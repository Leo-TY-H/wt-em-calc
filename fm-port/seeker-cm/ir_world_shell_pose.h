#pragma once
#include "optical_candidate.h"
#include "release_math.h"
namespace wt_sensor {
struct IrShellFrame {float position[3],quaternion[4],velocity[3],omega[3],time;};
static_assert(sizeof(IrShellFrame)==56,"Native body record prefix");
// 146c714f4..146c71720, nonnegative finite acos domain used by shell SLERP.
// No host acos and no pi/2 - asin substitution. FP-status callbacks omitted;
// all numeric instructions and constants retain their native association.
inline bool ir_shell_acos(float input,float& output){
    if(!(input>=0.f && input<=1.f))return false;
    unsigned exponent=(fbits(input)>>23)&255;
    if(exponent<0x65){output=fvalue(0x3fc90fdb);return true;}
    if(input==1.f){output=0.f;return true;}
    float z,root=0.f,a=input;
    if(exponent>=0x7e){z=(1.f-a)*.5f;root=__builtin_sqrtf(z);a=root;}else z=a*a;
    float ratio=fvalue(0xbc5b3fe1)-z*fvalue(0x3b81ce6b);
    ratio=ratio*z-fvalue(0x3d678bdd);ratio=ratio*z+fvalue(0x3e3c94dc);ratio=ratio*z;
    ratio=ratio/(fvalue(0x3f8d6fa5)-z*fvalue(0x3f561f0d));
    if(exponent<0x7e){
        float term=ratio*input;
        double tail=dvalue(0x3c91a62633145c07ull)-double(term);
        output=float(dvalue(0x3ff921fb54442d18ull)-(double(input)-tail));
    }else{
        float high=fvalue(fbits(root)&0xffff0000u),square=high*high,denominator=high+root;
        float twice_high=high*2.f,correction=(z-square)/denominator;
        float value=(root+root)*ratio;correction=correction+correction;
        output=(value+correction)+twice_high;
    }
    return true;
}
inline float ir_shell_fraction(const IrShellFrame& old,const IrShellFrame& current,float time){
    float duration=current.time-old.time;
    return magnitude(duration)>4.e-19f?(time-old.time)/duration:0.f;
}
// 14141d250..14141d663, source interface +38. Native history records are
// body+1c8 and body+244; the visual/post-body record +2c0 is not substituted.
// Fraction is not clamped. Unported scalar-sine arguments publish no pose.
inline bool ir_shell_slerp(const float* a,const float* b,float fraction,bool fused,float* output){
    float dot=(b[3]*a[3]+b[2]*a[2])+(b[1]*a[1]+b[0]*a[0]);
    float q[4];
    if(dot>=.9998999834060669f){
        for(unsigned j=0;j<4;++j)q[j]=(b[j]-a[j])*fraction+a[j];
    }else if(dot<=-.9998999834060669f){
        // This native branch preserves the opposite quaternion sign.
        for(unsigned j=0;j<4;++j)q[j]=(b[j]+a[j])*fraction-a[j];
    }else{
        float angle,sine,old_sine,new_sine;
        if(!ir_shell_acos(magnitude(dot),angle) || !release_sine(angle,fused,sine) ||
           !release_sine((1.f-fraction)*angle,fused,old_sine))return false;
        float inverse=1.f/sine,old_weight=old_sine*inverse,old_scaled[4];
        for(unsigned j=0;j<4;++j)old_scaled[j]=a[j]*old_weight;
        if(!release_sine(angle*fraction,fused,new_sine))return false;
        float new_weight=new_sine*inverse;
        for(unsigned j=0;j<4;++j){float endpoint=dot<0.f?fvalue(fbits(b[j])^0x80000000u):b[j];q[j]=endpoint*new_weight+old_scaled[j];}
    }
    float square=(q[3]*q[3]+q[2]*q[2])+(q[1]*q[1]+q[0]*q[0]);
    float result[4];
    if(square==0.f){for(float& value:result)value=0.f;}
    else{float inverse=1.f/__builtin_sqrtf(square);for(unsigned j=0;j<4;++j)result[j]=q[j]*inverse;}
    __builtin_memcpy(output,result,16);return true;
}
inline bool ir_shell_pose(const IrShellFrame& old,const IrShellFrame& current,float time,bool fused,CandidatePose& output){
    float fraction=ir_shell_fraction(old,current,time);CandidatePose result{};
    for(unsigned j=0;j<3;++j){
        result.position[j]=(current.position[j]-old.position[j])*fraction+old.position[j];
        result.velocity[j]=(current.velocity[j]-old.velocity[j])*fraction+old.velocity[j];
    }
    if(!ir_shell_slerp(old.quaternion,current.quaternion,fraction,fused,result.quaternion))return false;
    output=result;return true;
}
// Position-only virtual +40, 14141d670..14141d71f.
inline void ir_shell_position(const IrShellFrame& old,const IrShellFrame& current,float time,float* output){
    float fraction=ir_shell_fraction(old,current,time);
    for(unsigned j=0;j<3;++j)output[j]=(current.position[j]-old.position[j])*fraction+old.position[j];
}
// Candidate bounds virtual +50 is 1402a5300 and returns six zero floats.
inline void ir_shell_bounds(float* output){for(unsigned j=0;j<6;++j)output[j]=0.f;}
// Extent bounds virtual +60, 14141d720..14141d771. The source body's loaded
// caliber/length are +150/+180; current cloud radius is a signature input.
inline void ir_shell_extent_bounds(float caliber,float length,float* output){
    float c=caliber*.5f,l=.5f*length;
    output[0]=fvalue(fbits(l)^0x80000000u);output[1]=output[2]=fvalue(fbits(c)^0x80000000u);
    output[3]=l;output[4]=output[5]=c;
}
}
