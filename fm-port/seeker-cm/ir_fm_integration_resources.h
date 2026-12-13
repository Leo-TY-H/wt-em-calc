#pragma once
#include "cm_loadout_mass.h"
namespace wt_sensor {
// A resource remains identified by its actual ordered launcher entry. The
// guest key is a relocation identity, not a physical/seeker parameter.
struct IrFmCountermeasureResource {
    unsigned long long guest_key;
    CmWeaponMassInputs* current_inputs;
};
struct IrFmResourceBindings {
    IrFmCountermeasureResource* entries;unsigned count;
};
enum class IrFmResourceStatus {unhandled,ok,dependency};
inline IrFmCountermeasureResource* ir_fm_resource_find(IrFmResourceBindings& bindings,unsigned long long key){
    if(bindings.count && !bindings.entries)return nullptr;
    for(unsigned j=0;j<bindings.count;++j)if(bindings.entries[j].guest_key==key)return bindings.entries+j;
    return nullptr;
}
//Current RocketGun vtable146da8458: +0=1413ef750, +8=1413ef900,
//+30=1400ecd60 (RET). Read current count/state at each native callback.
inline IrFmResourceStatus ir_fm_resource_mass(IrFmResourceBindings& bindings,unsigned long long key,
        CmWeaponMassResult& output){
    auto* entry=ir_fm_resource_find(bindings,key);if(!entry)return IrFmResourceStatus::unhandled;
    if(!entry->current_inputs || !cm_weapon_mass(*entry->current_inputs,output))return IrFmResourceStatus::dependency;
    return IrFmResourceStatus::ok;
}
inline IrFmResourceStatus ir_fm_resource_drag(IrFmResourceBindings& bindings,unsigned long long key,float& output){
    auto* entry=ir_fm_resource_find(bindings,key);if(!entry)return IrFmResourceStatus::unhandled;
    if(!entry->current_inputs)return IrFmResourceStatus::dependency;
    output=cm_weapon_external_drag(*entry->current_inputs);return IrFmResourceStatus::ok;
}
inline IrFmResourceStatus ir_fm_resource_update(IrFmResourceBindings& bindings,unsigned long long key,unsigned live){
    (void)live;return ir_fm_resource_find(bindings,key)?IrFmResourceStatus::ok:IrFmResourceStatus::unhandled;
}
//Logical complete order comes from the loaded native weapon-controller list.
//Existing entries (including nulls and duplicates) must retain their order;
//the caller supplies insertion positions from its actual loaded CM list.
inline bool ir_fm_resource_order_preserves(const unsigned long long* existing,unsigned existing_count,
        const unsigned long long* combined,unsigned combined_count,const IrFmResourceBindings& bindings){
    if((existing_count && !existing) || (combined_count && !combined) || (bindings.count && !bindings.entries))return false;
    unsigned old=0;
    for(unsigned j=0;j<combined_count;++j){
        if(old<existing_count && combined[j]==existing[old]){++old;continue;}
        bool cm=false;for(unsigned k=0;k<bindings.count;++k)if(bindings.entries[k].guest_key==combined[j]){cm=true;break;}
        if(!cm)return false;
    }
    return old==existing_count;
}
//The original append helper writes this36-byte row before mass aggregation.
//Provided for the guest bridge; actual collection order stays in the existing
//collector. Byte35 is not written by the native helper and is preserved.
inline void ir_fm_resource_row(unsigned char* row,const CmWeaponMassResult& value){
    __builtin_memset(row,0,32);row[32]=0;row[33]=255;row[34]=0;
    __builtin_memcpy(row,&value.mass,4);__builtin_memcpy(row+20,value.position,12);
}
}
