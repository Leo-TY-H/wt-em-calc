#pragma once
#include "ir_manager.h"
#include "seeker_random.h"
namespace wt_sensor {
struct IrManagerLaunchServices {
    PointRayService point;
    void* context;
    unsigned (*assign_source_channel)(void*,unsigned char,bool); //14067e2f0
};
// 14402d9f0..14402dc28. The caller supplies the complete parent/controller
// object as bytes; no engine-owned controller algorithm is duplicated here.
// Rollback of assign_source_channel belongs to the enclosing tick transaction.
inline unsigned ir_manager_launch(const unsigned char* flight,const unsigned char* optical,
        const unsigned char* guidance_properties,unsigned char* state,unsigned state_size,
        const float* raw_body,unsigned& seed,const IrManagerLaunchServices& services){
    if(!flight || !optical || !guidance_properties || !state || state_size<0x230 || !raw_body)return 2;
    unsigned char work[0x230];__builtin_memcpy(work,state,sizeof(work));unsigned next=seed;
    float body[11];__builtin_memcpy(body,raw_body,40);body[10]=raw_body[13];
    if(optical_point_jitter(optical,work+0xe0,body,next,services.point))return 2;
    image_word_set(work,0x18c,0);__builtin_memset(work+0x198,0,8);image_word_set(work,0x1ac,0);__builtin_memset(work+0x1b8,0,8);work[0x1cc]=1;
    image_word_set(work,0x224,guidance_properties[0x4c]==1?2:guidance_properties[0x2c]==1?1:0);
    image_word_set(work,0x220,image_float(guidance_properties,0x84)>0.f);
    image_word_set(work,0x1e4,0);__builtin_memset(work+0x1f0,0,8);image_word_set(work,0x204,0);__builtin_memset(work+0x210,0,8);
    // All three draws are consumed even when the inertial point is invalid.
    // The native function advances the seed before conditionally evaluating
    // the stateless mixer. These draws have no additional observable state.
    if(work[0x150]==1){
        float error=image_float(flight,0x34);
        for(unsigned j=0;j<3;++j)image_float_set(work,0x154+j*4,seeker_random_signed(next)*error+image_float(work,0x154+j*4));
    }else next+=0xdaa66d2bu;
    if(ir_manager_signed(image_word(flight,0x38))>0){
        unsigned char tag=work[0x178];
        if(!services.assign_source_channel || services.assign_source_channel(services.context,tag,false))return 2;
        work[0x7d]=1;work[0x7e]=tag;work[0x7f]=0;
    }
    __builtin_memcpy(state,work,sizeof(work));seed=next;return 0;
}
}
