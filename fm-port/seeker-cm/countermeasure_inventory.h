#pragma once
#include "signature.h"
namespace wt_sensor {
struct InventoryProjectile {bool resolved;unsigned char is_cloud;float radar_multiplier;};
struct InventoryGroup {int remaining,flare_weight,chaff_weight;InventoryProjectile first;};
struct InventoryGun {
    bool present,native_class_matches,damaged;
    unsigned char flag_1a,flag_1b;
    u32 owner_flags90,owner_flags94;
    bool owner_optional_present,owner_optional_flag80;
    int owner_field3258;short synchronized_count;
    unsigned group_count;const InventoryGroup* groups;
};
struct CountermeasureCounts {int flares,chaff;};
inline int signed_word(u32 v){int result;__builtin_memcpy(&result,&v,4);return result;}
inline int add_word(int a,int b){return signed_word(u32(a)+u32(b));}
inline int multiply_word(int a,int b){return signed_word(u32(a)*u32(b));}
// 14147cfb0, with native class/damage/resource resolution supplied as typed state.
// Loaded weights are nonnegative and products fit signed 32-bit in valid inventory.
// The remainder is at most one for that native domain, so only its first source
// classification is needed. Unresolved resource references contribute neither type.
inline CountermeasureCounts countermeasure_counts(const InventoryGun* guns,unsigned count){
    CountermeasureCounts result{};
    for(unsigned i=0;i<count;++i){const auto& gun=guns[i];
        if(!gun.present || !gun.native_class_matches)continue;
        for(unsigned j=0;j<gun.group_count;++j){const auto& group=gun.groups[j];int available=0;
            if(!gun.damaged){
                if(gun.flag_1a!=1)available=group.remaining;
                else{
                    bool use_short=gun.flag_1b!=1;
                    if(gun.flag_1b==1){
                        if(gun.owner_flags90&0x100)use_short=(gun.owner_flags94&0x8001)==0x8001 && gun.owner_field3258!=0;
                        else use_short=!gun.owner_optional_present || gun.owner_optional_flag80;
                    }
                    if(use_short)available=gun.synchronized_count;
                    else for(unsigned k=0;k<gun.group_count;++k)available=add_word(available,gun.groups[k].remaining);
                }
            }
            int total=add_word(group.flare_weight,group.chaff_weight);if(total==0)continue;
            int flares=multiply_word(group.flare_weight,available)/total;
            int chaff=multiply_word(group.chaff_weight,available)/total;
            if(group.flare_weight>0)result.flares=add_word(result.flares,flares);
            if(group.chaff_weight>0)result.chaff=add_word(result.chaff,chaff);
            if(add_word(flares,chaff)<available && group.first.resolved){
                if(group.first.is_cloud==1 && group.first.radar_multiplier>.0010000000474974513f)result.chaff=add_word(result.chaff,1);
                else result.flares=add_word(result.flares,1);
            }
        }
    }
    return result;
}
// 141c62180: negative requests leave the current setting untouched.
inline void set_countermeasure_mode(int requested,int& current){if(requested>=0)current=requested%3;}
}
