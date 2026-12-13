#pragma once
#include "cm_motion.h"
#include "cm_attachment_getter.h"
namespace wt_sensor {
struct CmInitializationState {
    float elapsed710,field71c,clock388,lag38c;
    unsigned char terminal734,side68,attached_option672;
    float correction400[20],field454;
    unsigned source_seed45c,attached_count6c8;
    bool model3e0_present;
    unsigned animation3e8;
};
struct CmInitialFrame {float words[14];};
// Complete logical14142f3c0..14142f6d6. Clock source selection is the same
// current native branch as the firing attachment getter, retained explicitly.
// Services: refresh_owner; operated_property_slot1b0;
// attached_initialize_slot8(option,body56);
// attached_initialize_slot10(owner_present,body56,seed); animation_name_lookup.
// The optional attached calls remain observable and may mutate shared state.
// CM's loaded data currently has no attached guidance, so that branch is not
// replaced with a fabricated source or called solely to consume random draws.
template<class Services> inline void cm_initialize_common(CmMotionState& motion,
        CmInitializationState& state,const CmAttachmentClock& clock,const CmMotionWorld& world,
        float birth,Services& services){
    state.elapsed710=0.f;state.field71c=-1.f;motion.birth384=birth;
    state.clock388=static_cast<float>(cm_attachment_clock(clock));
    if(((unsigned(motion.owner58)&1u)|world.reference_epoch)!=motion.owner_epoch64)services.refresh_owner(motion);
    bool owner_present=(motion.owner58&~1ull)!=0;
    float lag=0.f;
    if(!owner_present || !(motion.owner.flags58&2)){
        float difference=state.clock388-birth;
        if(0.f<=difference)lag=difference;
    }
    state.lag38c=lag;state.terminal734=0;
    __builtin_memset(state.correction400,0,sizeof(state.correction400));
    state.correction400[15]=1.f;state.correction400[19]=1.f;
    motion.field450=-1.f;state.field454=0.f;
    if(((unsigned(motion.owner58)&1u)|world.reference_epoch)!=motion.owner_epoch64)services.refresh_owner(motion);
    owner_present=(motion.owner58&~1ull)!=0;
    if(owner_present)state.side68=motion.owner.side1010;
    if(motion.attached6b8_present){
        unsigned char operated84=services.operated_property_slot1b0();
        unsigned char option=operated84?state.attached_option672:1;
        CmInitialFrame frame;__builtin_memcpy(&frame,&motion.body244,56);
        services.attached_initialize_slot8(option,frame);
        // Native takes the seed copy after the first attached callback.
        unsigned seed=state.source_seed45c;
        if(((unsigned(motion.owner58)&1u)|world.reference_epoch)!=motion.owner_epoch64)services.refresh_owner(motion);
        owner_present=(motion.owner58&~1ull)!=0;
        services.attached_initialize_slot10(owner_present,frame,seed);
        state.attached_count6c8=0;
    }
    state.animation3e8=state.model3e0_present?services.animation_name_lookup_1400ed210("p_brake",7,0xcf6d97acu):0xffffffffu;
}
}
