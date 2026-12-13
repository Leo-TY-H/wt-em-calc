#pragma once
#include "cm_attachment_basis.h"
#include "cm_attachment_math.h"
namespace wt_sensor {
// Full 14144a020..14144ab98 numerical attachment composition. Caller resolves
// the five current gun Mat34 values and optional slot +114 roll. False leaves
// output untouched: scalar CRT angle outside the documented port domain.
struct CmAttachmentMath {
    bool cosine(float value,bool fused,float& out){return cm_attachment_cosine(value,fused,out);}
    bool sine(float value,bool fused,float& out){return release_sine(value,fused,out);}
};
template<class Math> inline bool cm_attachment_frame_with_math(const float* gun,bool slot_present,float roll,bool fused,float* output,Math& math){
    float frame[12];cm_attachment_basis(gun,frame);
    if(slot_present && magnitude(roll)>=0x1p-23f){
        float cosine,sine;
        // Actual function calls cosine first, then sine.
        if(!math.cosine(roll,fused,cosine) || !math.sine(roll,fused,sine))return false;
        float y[3]={frame[3],frame[4],frame[5]},z[3]={frame[6],frame[7],frame[8]};
        for(unsigned j=0;j<3;++j){frame[3+j]=sine*z[j]+cosine*y[j];frame[6+j]=z[j]*cosine-y[j]*sine;}
    }
    __builtin_memcpy(output,frame,48);return true;
}
inline bool cm_attachment_frame(const float* gun,bool slot_present,float roll,bool fused,float* output){
    CmAttachmentMath math;return cm_attachment_frame_with_math(gun,slot_present,roll,fused,output,math);
}
}
