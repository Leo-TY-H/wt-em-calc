#pragma once
#include "cm_motion.h"
namespace wt_sensor {
struct CmEntitySlot {unsigned short archetype,unused;unsigned generation_flags;};
struct CmEntityRegistry {
    const CmEntitySlot* slots;unsigned slot_count,live_limit,fallback_generation;
    bool locks_enabled;
};
struct CmLifecycleState {
    unsigned entity_id48;unsigned char control78,ownership148,expired758,active;
    int scene_index;float arming_distance378;CmBody* current244;
};
// These are native event headers, not invented component or UI identifiers.
constexpr unsigned long long cm_retire_event=0x100089fc2abcfull;
constexpr unsigned long long cm_destroy_event=cm_retire_event+0x4a37df02ull;
inline bool cm_event_target_valid(const CmEntityRegistry& r,unsigned id){
    unsigned index=id>>10;
    return index<r.live_limit && index<r.slot_count &&
        (((r.slots[index].generation_flags>>8)^id)&0x3ffu)==0 && r.slots[index].archetype!=0xffff;
}
inline bool cm_destroy_target_valid(const CmEntityRegistry& r,unsigned id){
    unsigned index=id>>10;if(index>=r.live_limit)return false;
    unsigned generation=index<r.slot_count?(r.slots[index].generation_flags>>8)&0x3ffu:r.fallback_generation;
    return (id&0x3ffu)==generation;
}
// Full logical1405ee9f0..1405eeae5. Registry inputs are read again after event
// delivery and locking, because those services may mutate the registry.
template<class Services> inline void cm_retire_now(CmLifecycleState& state,CmEntityRegistry& registry,Services& services){
    unsigned char ownership=state.ownership148;if(ownership==1)return;
    unsigned id=state.entity_id48;
    if(cm_event_target_valid(registry,id))services.send_event_1431017f0(id,cm_retire_event);
    if(ownership==2){
        bool locked=registry.locks_enabled;if(locked)services.registry_lock();
        if(cm_destroy_target_valid(registry,id))services.destroy_1402ceba0(id);
        if(locked)services.registry_unlock();
    }
}
// Full logical1405eeaf0..1405eec72. Queue services implement the original
//12-byte append/reserve/flush and optional lock. They must not discard commands
//or turn queuing into synchronous delivery. The native active byte clears
//before append, but ownership is re-read before the second event and set to1
//only after both possible appends.
template<class Services> inline void cm_remove_from_update(CmLifecycleState& state,Services& services){
    if(state.ownership148==1)return;
    unsigned id=state.entity_id48;state.active=0;
    if(id){
        services.queue_event_1405eeaf0(id,cm_retire_event);
        if(state.ownership148==2)services.queue_event_1405eeaf0(id,cm_destroy_event);
    }
    state.ownership148=1;
}
struct CmLifecycleWorld {
    float surface_height478,surface_offset47c,retire_depth2d20;
    unsigned char command_queue_mode;
};
enum class CmLifecycleAction {skip,continue_update,queued_retirement,retirement_requested,removal_call,missing_body};
struct CmRetirementCommand {CmLifecycleState* target;float position[3];};
// Command vtable146cb4b18, execute1403097f0..140309839: captured position,
// hit identity -1, null auxiliary pointer and zero vector1472b9630.
template<class Services> inline void cm_execute_retirement(CmRetirementCommand& command,
        CmEntityRegistry& registry,Services& services){
    const float zero[3]={0.f,0.f,0.f};
    services.end_effect_1402fde40(*command.target,command.position,-1,0ull,zero);
    cm_retire_now(*command.target,registry,services);
}
// Current Rocket entry branches of140308040: +1c0 is the false leaf
//1400ec570, +120 returns body+298 via1413d4410. Therefore the native arming gate
//is +378 <= body244.distance. Do not apply this vtable contract to Bombs.
//A newly set expired758 from the later frame callback does not re-enter here
//during the same source pass. Call this once on the state at scene-pass entry.
template<class Services> inline CmLifecycleAction cm_lifecycle_begin(CmLifecycleState& state,
        const CmLifecycleWorld& world,CmEntityRegistry& registry,Services& services){
    if(state.active!=1)return CmLifecycleAction::skip;
    state.scene_index=-1;
    if(static_cast<unsigned char>(state.control78-3u)<2){cm_remove_from_update(state,services);return CmLifecycleAction::removal_call;}
    if(!state.current244)return CmLifecycleAction::missing_body;
    float depth=world.surface_height478-(state.current244->position[1]+world.surface_offset47c);
    bool armed=state.arming_distance378<=state.current244->distance;
    bool underwater=armed && world.retire_depth2d20>0.f && world.retire_depth2d20<depth;
    if(state.expired758 || underwater){
        if(world.command_queue_mode==1){
            // Native40-byte command inside140308040 carries the entity
            //and this exact position; the queue consumer invokes the effect and
            //retirement services later. It is not an immediate erase.
            services.queue_retirement_140308040(state,state.current244->position);
            return CmLifecycleAction::queued_retirement;
        }
        const float zero[3]={0.f,0.f,0.f};
        services.end_effect_1402fde40(state,state.current244->position,-1,0ull,zero);
        cm_retire_now(state,registry,services);
        return CmLifecycleAction::retirement_requested;
    }
    return CmLifecycleAction::continue_update;
}
}
