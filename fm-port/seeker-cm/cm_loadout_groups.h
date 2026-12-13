#pragma once
#include "countermeasure_inventory.h"
namespace wt_sensor {
inline bool cm_loadout_name_equal(const char* a,const char* b){
    if(!a)a="";if(!b)b="";while(*a && *a==*b){++a;++b;}return *a==*b;
}
struct CmLoadoutModification {
    const char* bullet_mod;const char* additive_bullet_mod;
};
struct CmLoadoutModificationNode {
    const char* name;bool effects_present;CmLoadoutModification effects;
};
//1410abe00..1410ac538: vehicle effects child wins as a whole, including an
//empty child. Only an absent child falls back to global modification effects.
//This resolver neither merges effects nor tests researched/enabled status.
inline bool cm_resolve_modification_effects(const char* name,
        const CmLoadoutModificationNode* vehicle,unsigned vehicle_count,
        const CmLoadoutModificationNode* global,unsigned global_count,
        const CmLoadoutModification*& result){
    result=nullptr;
    for(unsigned j=0;j<vehicle_count;++j)if(cm_loadout_name_equal(vehicle[j].name,name)){
        if(vehicle[j].effects_present){result=&vehicle[j].effects;return true;}break;
    }
    for(unsigned j=0;j<global_count;++j)if(cm_loadout_name_equal(global[j].name,name)){
        if(global[j].effects_present){result=&global[j].effects;return true;}break;
    }
    return false;
}
struct CmLoadoutWeaponNode {
    const char* kind;bool dummy;int bullet_set_available;
    const char* asset;int bullets;
    bool cartridge_present;int cartridge;
};
struct CmLoadoutWeaponDefinition {
    bool is_bullet_belt;int cartridge;
    const char*const* child_names;unsigned child_count;
};
struct CmLoadoutGroupRow {
    const char* modification;int cartridges,common_divisor,ratio;
};
struct CmLoadoutGroupScratch {
    const char** modifications;unsigned modification_capacity;
    const char** unique_names;unsigned unique_capacity;
};
struct CmLoadoutGroupWorld {
    unsigned char flag147bc86ed;bool config_present;unsigned char flag2500;
};
//Logical1414a9450..1414aa7ce. This produces grouping/cartridge ratios for the
//resolved Weapon/weapon collection; it does not choose the live ammunition mix.
//Native defaults are dummy=false, bulletSetAvailiable=-1, bullets=0,
//isBulletBelt=true, gun bulletsCartridge=1 with mount override then max(...,1).
//Required inputs preserve native child order and missing-vs-empty strings.
template<class Services> inline bool cm_loadout_group_rows(
        const char*const* vehicle_modification_names,unsigned modification_count,
        const CmLoadoutWeaponNode* weapons,unsigned weapon_count,
        const CmLoadoutGroupWorld& world,CmLoadoutGroupRow* rows,unsigned row_capacity,
        CmLoadoutGroupScratch& scratch,Services& services){
    if((modification_count && !vehicle_modification_names) || (weapon_count && (!weapons || !rows)) || row_capacity<weapon_count)return false;
    for(unsigned j=0;j<weapon_count;++j)rows[j]={nullptr,0,0,1};
    unsigned names=0;
    for(unsigned j=0;j<modification_count;++j){
        const CmLoadoutModification* modification=nullptr;bool resolved=false;
        if(!services.resolve_modification_1410abe00(vehicle_modification_names[j],modification,resolved))return false;
        if(!resolved)continue;if(!modification)return false;
        //A present empty bulletMod suppresses the additive fallback.
        const char* name=modification->bullet_mod?modification->bullet_mod:modification->additive_bullet_mod;
        if(name && *name){if(!scratch.modifications || names>=scratch.modification_capacity)return false;scratch.modifications[names++]=name;}
    }
    if(!names)return true;
    unsigned unique=0;
    for(unsigned j=0;j<weapon_count;++j){
        const auto& weapon=weapons[j];
        if(!(cm_loadout_name_equal(weapon.kind,"Weapon") || cm_loadout_name_equal(weapon.kind,"weapon")) || weapon.dummy || weapon.bullet_set_available>=0 || !weapon.asset || !*weapon.asset || weapon.bullets<=0)continue;
        unsigned char load_policy=(!world.flag147bc86ed && world.config_present)?static_cast<unsigned char>(world.flag2500^1):1;
        const CmLoadoutWeaponDefinition* definition=nullptr;
        if(!services.weapon_definition_140ec7ab0(weapon.asset,load_policy,definition))return false;
        //A native failed/null resource is queried as an empty block whose
        //isBulletBelt default is true, and therefore does not form a row.
        if(!definition)continue;
        if(definition->is_bullet_belt){services.release_weapon_definition(definition);continue;}
        if(definition->child_count && !definition->child_names)return false;
        const char* chosen=nullptr;
        for(unsigned m=0;m<names && !chosen;++m)for(unsigned c=0;c<definition->child_count;++c)
            if(cm_loadout_name_equal(scratch.modifications[m],definition->child_names[c])){chosen=scratch.modifications[m];break;}
        if(chosen){
            int cartridge=weapon.cartridge_present?weapon.cartridge:definition->cartridge;
            if(cartridge<2)cartridge=1;
            int numerator=add_word(add_word(weapon.bullets,cartridge),-1);
            rows[j].modification=chosen;rows[j].cartridges=numerator/cartridge;
        }
        services.release_weapon_definition(definition);
        if(chosen){
            bool exists=false;for(unsigned n=0;n<unique;++n)if(cm_loadout_name_equal(scratch.unique_names[n],chosen)){exists=true;break;}
            if(!exists){if(!scratch.unique_names || unique>=scratch.unique_capacity)return false;scratch.unique_names[unique++]=chosen;}
        }
    }
    for(unsigned n=0;n<unique;++n){
        int common=0;
        for(unsigned j=0;j<weapon_count;++j)if(cm_loadout_name_equal(rows[j].modification,scratch.unique_names[n])){
            int remainder=rows[j].cartridges;
            while(remainder){if(common==(-2147483647-1) && remainder==-1)return false;int next=common%remainder;common=remainder;remainder=next;}
        }
        if(!common)return false; //The original IDIV requires nonzero GCD.
        for(unsigned j=0;j<weapon_count;++j)if(cm_loadout_name_equal(rows[j].modification,scratch.unique_names[n])){
            if(rows[j].cartridges==(-2147483647-1) && common==-1)return false;
            rows[j].common_divisor=common;rows[j].ratio=rows[j].cartridges/common;
        }
    }
    return true;
}
}
