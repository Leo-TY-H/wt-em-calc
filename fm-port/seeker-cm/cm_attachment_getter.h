#pragma once
#include "cm_attachment.h"
#include "cm_attachment_composition.h"
#include "countermeasure_inventory.h"
namespace wt_sensor {
struct CmAttachmentClock {
    bool network_present;unsigned char flag34b,flag34c;
    bool optional_present;unsigned char optional_flag5e9;
    double network70,world2e0,optional638;
};
// Inline resolver at 1414498a2..141449e57 and 141449f0b..141449f72.
inline double cm_attachment_clock(const CmAttachmentClock& c){
    if(c.network_present && !c.flag34b && !c.flag34c)return c.network70;
    if(c.optional_present && c.optional_flag5e9==1)return c.optional638;
    return c.world2e0;
}
struct CmAttachmentInput {
    const float* gun_matrices; // +98,+c8,+f8,+128,+158: five Mat34 in address order.
    const float* caller;const float* mount1b8;const float* default188;
    const float (*emitters)[12];unsigned emitter_count,emitter_storage_count;
    const float* hook248;bool force_slot,apply_emitter;
    bool slot_present;float slot_roll114;bool fused;
    int requested_index;bool interface4a0_present;unsigned char animation479;
    float stamp30c,rate4d4;
};
enum class CmAttachmentStatus {ok,scalar_domain,invalid_storage};
// Full numerical/control function 141448ff0..14144a012, with exact resolved
// inputs. Services preserve virtual animation_enabled(), capacity() twice,
// available_selected(), repeated time() reads and cosine()/sine() arithmetic.
// Services may inherit CmAttachmentMath. Invalid storage is a caller
// contract failure, never an invented identity/default frame.
template<class Services> inline CmAttachmentStatus cm_attachment_getter(
        const CmAttachmentInput& p,Services& service,float* output){
    if(!p.caller || !output)return CmAttachmentStatus::invalid_storage;
    if(p.hook248 && !p.force_slot){cm_attachment_hook(p.hook248,p.caller,output);return CmAttachmentStatus::ok;}
    if(!p.gun_matrices || !p.mount1b8)return CmAttachmentStatus::invalid_storage;
    float basis[12],core[12],result[12];
    if(!cm_attachment_frame_with_math(p.gun_matrices,p.slot_present,p.slot_roll114,p.fused,basis,service))return CmAttachmentStatus::scalar_domain;
    cm_attachment_core(basis,p.caller,p.mount1b8,core);
    if(!p.apply_emitter){
        __builtin_memcpy(result,core,48);
    }else if(p.requested_index<0 || unsigned(p.requested_index)>=p.emitter_count){
        if(!p.default188)return CmAttachmentStatus::invalid_storage;
        cm_attachment_emitter(core,p.default188,true,result);
    }else{
        if(!p.emitters)return CmAttachmentStatus::invalid_storage;
        if(p.interface4a0_present && service.animation_enabled() && p.animation479){
            int first_capacity=service.capacity(),second_capacity=service.capacity();
            int available=service.available_selected();
            int raw=add_word(add_word(p.requested_index,signed_word(0u-unsigned(second_capacity))),available);
            unsigned selected=raw>0?unsigned(raw):0u;
            if(selected>=p.emitter_count){__builtin_memset(output,0,48);return CmAttachmentStatus::ok;}
            float stamp=p.stamp30c;
            __builtin_memcpy(result,p.emitters[selected],48);
            if(double(stamp)>service.time()){
                int last=add_word(first_capacity,-1);
                int current_available=service.available_selected();
                if(unsigned(p.requested_index)!=unsigned(last)-unsigned(current_available)){
                    double elapsed=service.time()-double(p.stamp30c);
                    float weight=float(double(p.rate4d4)*elapsed+1.0);
                    int next=add_word(int(selected),1);if(next>=last)next=last;
                    // The native next-row read is not checked against logical
                    // count. Preserve it when the caller supplies that allocated
                    // row, and fail only if its bytes are unavailable here.
                    if(next<0 || unsigned(next)>=p.emitter_storage_count)return CmAttachmentStatus::invalid_storage;
                    for(unsigned j=9;j<12;++j){float other=p.emitters[next][j];result[j]=(result[j]-other)*weight+other;}
                }
            }
        }else cm_attachment_emitter(core,p.emitters[p.requested_index],false,result);
    }
    __builtin_memcpy(output,result,48);return CmAttachmentStatus::ok;
}
// Rocket builder attachment provider 141436160..1414361ae. The available count
// call happens even when the caller supplies a nonnegative emitter index.
template<class Services> inline CmAttachmentStatus cm_launch_attachment(
        CmAttachmentInput input,int context_index,Services& services,float* output){
    int available=services.available_selected();input.requested_index=add_word(available,-1);
    if(context_index>=0)input.requested_index=context_index;
    const float identity[12]={1.f,0.f,0.f,0.f,1.f,0.f,0.f,0.f,1.f,0.f,0.f,0.f};
    input.caller=identity;input.apply_emitter=true;input.force_slot=true;
    return cm_attachment_getter(input,services,output);
}
}
