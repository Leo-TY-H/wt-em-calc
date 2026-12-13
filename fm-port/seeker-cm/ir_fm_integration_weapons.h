#pragma once
#include "countermeasure_weapon.h"
namespace wt_sensor {
//1413de930, RocketGun virtual+D0. Preserve the two distinct damage queries;
//the second is reached only after the first passes and flag705 is clear.
template<class Damage> inline unsigned ir_fm_gun_available(unsigned long long key,const InventoryGun& inventory,
        unsigned selected,unsigned char flag705,bool only_selected,Damage& service,bool& available){
    available=false;bool damaged=false;if(!service.damage(key,damaged))return 2;
    if(damaged || flag705)return 0;
    if(!service.damage(key,damaged))return 2;if(damaged)return 0;
    if(!(inventory.flag_1a==1 && weapon_uses_synchronized_count(inventory)) &&
       ((only_selected && (selected>=inventory.group_count || !inventory.groups)) || (inventory.group_count && !inventory.groups)))return 2;
    InventoryGun current=inventory;current.damaged=false;
    available=weapon_available_rounds(current,selected,only_selected)!=0;return 0;
}
template<class Damage> inline unsigned ir_fm_gun_count(unsigned long long key,const InventoryGun& inventory,
        unsigned selected,bool only_selected,Damage& service,int& count){
    bool damaged=false;if(!service.damage(key,damaged))return 2;
    if(damaged){count=0;return 0;}
    if(!(inventory.flag_1a==1 && weapon_uses_synchronized_count(inventory)) &&
       ((only_selected && (selected>=inventory.group_count || !inventory.groups)) || (inventory.group_count && !inventory.groups)))return 2;
    InventoryGun current=inventory;current.damaged=false;count=weapon_available_rounds(current,selected,only_selected);return 0;
}
struct IrFmSelectionGun {
    unsigned long long key,property_key,vtable_key;int property80;unsigned trigger10;
    const InventoryGun* inventory;unsigned selected62c;unsigned char flag705;
};
struct IrFmSelectionPylon {const IrFmSelectionGun* const* guns;unsigned count;};
struct IrFmSelectionList {const IrFmSelectionGun* const* guns;unsigned count;};
//14147f230, current RocketGun domain (virtual198=-1). This is the loaded
//array/pair algorithm, not the later CM pending-request/salvo selector.
template<class Damage> inline unsigned ir_fm_selected_rocketgun(const IrFmSelectionList& list,unsigned channel,
        bool owner_kind_zero,int selected_slot,const IrFmSelectionPylon* pylons,unsigned pylon_count,
        bool allow_unavailable,Damage& damage,const IrFmSelectionGun*& output){
    (void)allow_unavailable; //The original still queries virtual198; its RocketGun leaf is always-1.
    output=nullptr;if(list.count && !list.guns)return 2;
    const IrFmSelectionGun* selected=nullptr;
    if(owner_kind_zero && selected_slot>=0 && unsigned(selected_slot)<pylon_count){
        if(!pylons)return 2;const auto& p=pylons[selected_slot];
        if(p.count){if(!p.guns || !p.guns[0])return 2;
            if(p.guns[0]->trigger10==channel)selected=p.guns[0];}
    }
    auto eligible=[&](const IrFmSelectionGun* gun,bool& available)->unsigned{
        available=false;if(!gun)return 0;if(!gun->inventory || gun->vtable_key!=0x146da8458ull)return 2;
        return ir_fm_gun_available(gun->key,*gun->inventory,gun->selected62c,gun->flag705,true,damage,available);
    };
    if(!owner_kind_zero){for(unsigned j=0;j<list.count;++j){bool available;
            if(eligible(list.guns[j],available))return 2;if(available){output=list.guns[j];return 0;}}
        return 0;
    }
    for(unsigned base=0;base<list.count;base+=2){int amounts[2]={0,0};unsigned width=list.count-base<2?1:2;
        for(unsigned side=0;side<width;++side){auto* gun=list.guns[base+side];bool available;
            if(eligible(gun,available))return 2;if(!available)continue;
            if(selected && selected->property_key){if(!gun->property_key)continue;
                if(gun->property80>=0 && selected->property80>=0){if(gun->property80!=selected->property80)continue;}
                else if(gun->property_key!=selected->property_key)continue;}
            if(ir_fm_gun_count(gun->key,*gun->inventory,gun->selected62c,true,damage,amounts[side]))return 2;
        }
        if((amounts[0]>amounts[1]?amounts[0]:amounts[1])>0){output=list.guns[base+(amounts[0]<amounts[1])];return 0;}
    }
    return 0;
}
}
