#pragma once
#include "countermeasure_inventory.h"
namespace wt_sensor {
// Owner predicate in 1413de530, and the negative-count arm at 1413e8343.
inline bool weapon_uses_synchronized_count(const InventoryGun& gun){
    if(gun.flag_1b!=1)return true;
    if(gun.owner_flags90&0x100)
        return (gun.owner_flags94&0x8001)==0x8001 && gun.owner_field3258!=0;
    return !gun.owner_optional_present || gun.owner_optional_flag80;
}
// Complete numeric count leaf 1413de530..1413de677. Valid selected group index;
// damage is an explicit result of 14144d6d0. No native class check in this leaf.
inline int weapon_available_rounds(const InventoryGun& gun,unsigned selected,bool only_selected){
    if(gun.damaged)return 0;
    if(gun.flag_1a==1 && weapon_uses_synchronized_count(gun))return gun.synchronized_count;
    if(only_selected)return gun.groups[selected].remaining;
    int total=0;for(unsigned i=0;i<gun.group_count;++i)total=add_word(total,gun.groups[i].remaining);
    return total;
}
struct WeaponTiming {
    float now,caller_scale,gun_interval,random_k,reload_time,jammed_reload_time,change_type_reload_time;
    u32 owner_flags94,unit_id,weapon_index,entity_id,selected_group,pattern_count;
    unsigned short sequence;
    unsigned char allow_unit_reload_mult,flag705,arg_reload,arg_change;
    bool owner_present,tick_object_present,native_class_matches;
    int crew_channel;
    const float* ammunition_intervals;
};
// CVTTSD2SI integer result, including the native indefinite result. FP exception
// status is outside this component. Arithmetic thereafter wraps in uint32.
inline u32 weapon_time_bucket(double value){
    if(!(value>=-2147483648.0 && value<2147483648.0))return 0x80000000u;
    return u32(static_cast<int>(value));
}
// Complete numeric function 1413df120..1413df3cd. Services expose the original
// owner reload getter, optional tick-interval getter, and entity reload modifier
// in call order. Their world/crew implementations must be bound separately.
template<class Services> inline float weapon_shot_interval(const WeaponTiming& p,Services& services){
    float unit_multiplier=1.0f;
    if(p.allow_unit_reload_mult==1 && p.owner_present)
        unit_multiplier=services.unit_reload_multiplier(p.crew_channel);
    unsigned index=p.sequence%(p.pattern_count>=2?p.pattern_count:1);
    float selected=p.ammunition_intervals[index];
    float interval=selected>0.0f?selected:p.gun_interval;
    float jitter=1.0f;
    if(p.owner_present){
        // Native doubles at 1472ba070 / 1472ba110 are widened float32 values,
        // not exact mathematical 1/48 or 1/24.
        double period;
        if((p.owner_flags94&0x8001)==0x8001)period=0.02083333395421505;
        else if(p.tick_object_present)period=double(services.tick_interval());
        else period=0.0416666679084301;
        u32 bucket=weapon_time_bucket(double(p.now)/period)+1u;
        u32 seed=(p.unit_id&0x7ffu)*bucket+p.weapon_index*0x7edu+0x9f6d1b76u;
        u32 mixed=seed^(seed>>16);
        unsigned long long product=static_cast<unsigned long long>(mixed)*0x21f0aaadu;
        u32 word=u32(product)^u32(product>>32),bits=0x3f800000u|(word>>9);
        float draw;__builtin_memcpy(&draw,&bits,4);
        draw=draw+draw;draw=draw+-3.0f;
        jitter=draw*p.random_k+1.0f;
    }
    float delay;
    if(p.reload_time>0.0f){
        if(p.arg_reload){
            delay=p.flag705==1?p.jammed_reload_time:p.reload_time;
            delay=delay*unit_multiplier;
        }else if(p.arg_change){
            // flag705 is a native Boolean (0/1) at this API boundary.
            delay=p.flag705?p.jammed_reload_time:p.change_type_reload_time;
        }else delay=jitter*interval;
    }else{
        delay=interval*unit_multiplier;
        delay=delay*jitter;
    }
    float world_multiplier=p.owner_present?
        services.entity_reload_multiplier(p.entity_id,p.weapon_index,p.native_class_matches?p.selected_group:0u):1.0f;
    delay=delay*p.caller_scale;
    return delay*world_multiplier;
}
struct WeaponShotSequence {
    float field500,field650;
    unsigned short sequence;
    signed char requests;
};
// 1413e80c8..1413e8118, after the parent has reached shot completion.
inline void complete_weapon_shot(WeaponShotSequence& state,float now,u32 cluster){
    state.field500=now;state.field650=now;
    state.sequence=static_cast<unsigned short>(state.sequence+1u);
    if(state.requests>0){
        unsigned char bits=static_cast<unsigned char>(static_cast<unsigned char>(state.requests)-cluster);
        signed char remaining;__builtin_memcpy(&remaining,&bits,1);
        state.requests=remaining>0?remaining:0;
    }
}
struct WeaponGroupConsumption {
    int remaining,initial,base_capacity,pattern_count,cartridge_size;
    unsigned char cartridge_flag98;
};
// 1413e82ad..1413e857e, excluding the later group-switch/UI branches.
// Caller supplies the exact global 147c043d8 and owner predicate. Cartridge
// size must be positive, as required by the native IDIV instruction.
inline int consume_weapon_group(WeaponGroupConsumption& group,int cluster,bool preserve_count,
                                bool synchronized_owner){
    if(group.remaining<0 && synchronized_owner)return 1;
    if(preserve_count)return group.remaining;
    int remaining=add_word(group.remaining,signed_word(0u-u32(cluster)));
    if(remaining<=0)remaining=0;
    group.remaining=remaining;
    int initial=group.pattern_count?group.initial:group.base_capacity;
    int used=initial>0?add_word(initial,signed_word(0u-u32(remaining))):remaining;
    if(used%group.cartridge_size==0)group.cartridge_flag98=0;
    return remaining;
}
}
