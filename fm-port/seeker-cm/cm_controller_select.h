#pragma once
#include "countermeasure_inventory.h"
#include "weapon_request.h"
namespace wt_sensor {
struct CmSelectorGun {
    unsigned long long key,vtable_key;
    InventoryGun inventory;
    unsigned selected62c;unsigned char pending528;
    unsigned char external4c8,separate4c9,realistic4ca;int salvo4cc;
    unsigned kind14;
    float field298,field29c;short pylon2a4;
    unsigned char block2e2,mask2e4;
    bool pylon_table_present;const short* pylon_first_types;unsigned pylon_count;
};
struct CmSelectorWorld {
    bool network_force;unsigned char mode35,flag372,flag373,flag48c;
    unsigned char fm_flag7da8;float fm_field2b64;
    bool player_event100;
};
struct CmSelectorEntry {unsigned gun;int groups;};
struct CmSelectorBuffer {
    CmSelectorEntry* entries;unsigned count,logical_capacity,storage_capacity;
    unsigned char* group_indices;unsigned group_storage_capacity;
};
struct CmSelectorInputs {
    unsigned first_mask,second_mask;
    unsigned char salvo3628;
    bool selected_mismatch_override; //native world+cfe / selected type !=14 gate.
    float delta,now;
};
//The two masks retain the actual independent control-channel queries from
//141489de0, rather than treating its generic141485310 calls (all mask0) as CM.
struct CmControlRequest {unsigned mask;bool active;};
template<class Controls> inline CmControlRequest cm_countermeasure_control_request(
        unsigned char owner_flagf69,Controls& controls){
    unsigned char state=controls.state_slot28(14);int count=controls.count_slot30(14);
    unsigned mask=0;
    if(!controls.channel_seen_slot80(0))mask=controls.channel_state_slot78(0);
    controls.channel_reset_slot88(0);
    if(!controls.channel_seen_slot80(1))if(controls.channel_state_slot78(1))mask+=2;
    controls.channel_reset_slot88(1);controls.reset_slot38(14);
    return {mask,state && (count==0 || mask!=0) && !(owner_flagf69&0x20)};
}
template<class Controls> inline void cm_countermeasure_effective_masks(unsigned requested,
        Controls& controls,unsigned& first,unsigned& second){
    unsigned char a=controls.channel_state_slot78(0),b=controls.channel_state_slot78(1);
    first=unsigned(a)&requested;second=b?(requested&~1u):0u;
}
inline bool cm_selector_weight(const InventoryGroup& group,bool first,bool second){
    return (first && group.flare_weight>0) || (second && group.chaff_weight>0);
}
template<class Services> inline bool cm_selector_amount(CmSelectorGun& gun,unsigned group,
        Services& services,int& amount){
    auto& p=gun.inventory;if(group>=p.group_count || !p.groups)return false;
    if(!p.flag_1a){amount=p.groups[group].remaining;return true;}
    bool damaged;if(!services.damage_14144d6d0(gun,damaged))return false;
    if(damaged){amount=0;return true;}
    if(p.flag_1a!=1){amount=p.groups[group].remaining;return true;}
    bool use_short=p.flag_1b!=1;
    if(p.flag_1b==1){
        if(p.owner_flags90&0x100)use_short=(p.owner_flags94&0x8001)==0x8001 && p.owner_field3258!=0;
        else use_short=!p.owner_optional_present || p.owner_optional_flag80;
    }
    if(use_short)amount=p.synchronized_count;
    else{if(gun.selected62c>=p.group_count)return false;amount=p.groups[gun.selected62c].remaining;}
    return true;
}
//The first availability scan reads an eligible group's amount twice. The
//group-count/request-list scans read it once. Preserve the damage-query order
//for belt-backed launchers; these are not cached into one invented total.
template<class Services> inline bool cm_selector_total(CmSelectorGun& gun,bool first,bool second,
        Services& services,int& amount){
    amount=0;const auto& p=gun.inventory;
    for(unsigned g=0;g<p.group_count;++g){
        if(!first && !second){if(p.flag_1a==1){bool ignored;if(!services.damage_14144d6d0(gun,ignored))return false;}continue;}
        int available;if(!cm_selector_amount(gun,g,services,available))return false;
        if(available>0 && cm_selector_weight(p.groups[g],first,second)){
            if(!cm_selector_amount(gun,g,services,available))return false;
            if(p.groups[g].flare_weight>0 || p.groups[g].chaff_weight>0)amount=add_word(amount,available);
        }
    }
    return true;
}
template<class Services> inline bool cm_selector_group_count(CmSelectorGun& gun,bool first,bool second,
        Services& services,int& count,unsigned char* indices=nullptr,unsigned storage=0){
    count=0;const auto& p=gun.inventory;
    for(unsigned g=0;g<p.group_count;++g){
        if(!first && !second){if(p.flag_1a==1){bool ignored;if(!services.damage_14144d6d0(gun,ignored))return false;}continue;}
        int available;if(!cm_selector_amount(gun,g,services,available))return false;
        if(available>0 && cm_selector_weight(p.groups[g],first,second)){
            if(indices){if(unsigned(count)>=storage)return false;indices[count]=static_cast<unsigned char>(g);}
            count=add_word(count,1);
        }
    }
    return true;
}
template<class Services> inline bool cm_selector_available(CmSelectorGun* gun,bool first,bool second,
        unsigned attempt,const CmSelectorWorld& world,Services& services,int& available){
    available=0;if(!gun)return true;
    if(gun->vtable_key!=0x146da8458ull)return false; //current CM RocketGun contract.
    int total;if(!cm_selector_total(*gun,first,second,services,total))return false;
    if(gun->selected62c>=gun->inventory.group_count || !gun->inventory.groups)return false;
    int pending=cm_selector_weight(gun->inventory.groups[gun->selected62c],first,second)?request_signed_byte(gun->pending528):0;
    if(!gun->external4c8 && !world.fm_flag7da8 && !world.flag48c && !(world.fm_field2b64>=.9700000286102295f))return true; //1472d9eb0
    bool damaged;if(!services.damage_14144d6d0(*gun,damaged))return false;if(damaged)return true;
    bool pylon_block=false;
    if((world.flag373 || gun->field29c>0.f) && gun->pylon_table_present && gun->pylon2a4>=0 && unsigned(gun->pylon2a4)<gun->pylon_count){
        if(!gun->pylon_first_types)return false;pylon_block=gun->pylon_first_types[gun->pylon2a4]==0;
    }
    unsigned char block=gun->block2e2;if(gun->field298<=0.f)block=0;
    if(!(world.flag372&gun->mask2e4))block=gun->block2e2;
    if(block || pylon_block || (!world.network_force && total==0))return true;
    //RocketGun virtual+198 is the native -1 leaf14026cc10: no indexed
    //controller-counter gate applies to this class.
    int threshold=attempt?total:1;
    if(pending<threshold)available=signed_word(unsigned(total)-unsigned(pending));
    return true;
}
template<class Services> inline bool cm_selector_append(CmSelectorBuffer& out,unsigned gun,
        CmSelectorGun& source,bool first,bool second,Services& services){
    int groups;if(!cm_selector_group_count(source,first,second,services,groups))return false;
    if(out.count==out.logical_capacity){
        unsigned wanted=out.logical_capacity?(out.logical_capacity>511?out.count+((out.count+1)>>1):out.count*2):2;
        if(!services.reserve_selection(out,wanted) || !out.entries || out.storage_capacity<wanted)return false;
        out.logical_capacity=wanted;
    }
    out.entries[out.count++]={gun,groups};return true;
}
//Actual channel14 paired selection in141489de0, cross-checked against its
//generic counterpart141485310. Pair order follows the loaded gun array. Start
//with the fuller side (left on ties), alternate matched counts, then consume
//the excess side before moving to the next pair. Automatic mode retries once
//only if the first attempt selected no records. Flare and chaff passes each
//make their own selection after the preceding pass's request mutations.
template<class Services> inline bool cm_select_countermeasures(CmSelectorGun*const* guns,unsigned gun_count,
        const CmSelectorInputs& input,const CmSelectorWorld& world,CmSelectorBuffer& buffer,Services& services){
    if(gun_count && !guns)return false;
    if(!gun_count && world.player_event100){services.no_launchers_1419bb2a0(4,0x9f,0x9f);return true;}
    if(!services.owner_pose_slot88())return false;
    unsigned salvo=request_signed_byte(input.salvo3628)>0?input.salvo3628:0;
    if(input.selected_mismatch_override)salvo=0;
    for(unsigned pass=0;pass<2;++pass){
        unsigned bit=1u<<pass;bool first=input.first_mask&bit,second=input.second_mask&bit;
        for(unsigned attempt=0;attempt<2;++attempt){
            buffer.count=buffer.logical_capacity=0;unsigned limit=0xffffffffu;
            for(unsigned base=0;base<gun_count;base+=2){
                if(signed_word(limit)>=0 && limit<=buffer.count)break;
                int left=0,right=0;
                if(!cm_selector_available(guns[base],first,second,attempt,world,services,left) ||
                   (base+1<gun_count && !cm_selector_available(guns[base+1],first,second,attempt,world,services,right)))return false;
                if(signed_word(limit)<0){
                    int maximum=left>right?left:right;if(maximum<=0)continue;
                    limit=salvo;
                    if(!limit){
                        CmSelectorGun* chosen=guns[base+(left<right)];if(!chosen)return false;limit=1;
                        if((chosen->realistic4ca || world.mode35==1) && !chosen->separate4c9)limit=chosen->salvo4cc<2?1:unsigned(chosen->salvo4cc);
                    }
                }
                int minimum=left<right?left:right;
                if(minimum>0 && buffer.count<limit){
                    unsigned side=unsigned(left<right);int paired=multiply_word(minimum,2);
                    for(int j=0;j<paired && buffer.count<limit;++j,side^=1){
                        if(!guns[base+side] || !cm_selector_append(buffer,base+side,*guns[base+side],first,second,services))return false;
                    }
                }
                if(left>right && buffer.count<limit){
                    int remaining=signed_word(unsigned(left)-unsigned(right));
                    for(int j=0;j<remaining && buffer.count<limit;++j)if(!guns[base] || !cm_selector_append(buffer,base,*guns[base],first,second,services))return false;
                }else if(right>left && buffer.count<limit){
                    int remaining=signed_word(unsigned(right)-unsigned(left));
                    for(int j=0;j<remaining && buffer.count<limit;++j)if(base+1>=gun_count || !guns[base+1] || !cm_selector_append(buffer,base+1,*guns[base+1],first,second,services))return false;
                }
            }
            bool selected=buffer.count!=0;
            for(unsigned i=0;i<buffer.count;++i){
                const auto& entry=buffer.entries[i];auto& gun=*guns[entry.gun];
                if(world.network_force && !services.set_count_slot_e0(gun,1))return false;
                if(gun.kind14-3u<7u && !services.category_counter_141489850(gun.kind14))return false;
                if(!gun.external4c8 && (world.fm_flag7da8 || world.flag48c==1))if(!services.fm_fire_143270c90())return false;
                int groups=0;
                if(gun.inventory.flag_1a==0 && gun.inventory.group_count>1)
                    if(!cm_selector_group_count(gun,first,second,services,groups,buffer.group_indices,buffer.group_storage_capacity))return false;
                if(groups){if(!services.queue_1413e13d0(gun,buffer.group_indices,unsigned(groups),0.f,input.delta,input.now,false))return false;}
                else if(!services.admit_slot120(gun,entry.groups,0.f,input.delta,input.now,false))return false;
                if((groups || entry.groups>0) && world.player_event100)if(!services.selection_event_1430cbd30())return false;
            }
            if(world.player_event100 && !services.warning_after_attempt(guns,gun_count,selected?buffer.entries[0].groups:0))return false;
            if(buffer.logical_capacity)services.release_selection(buffer);
            if(salvo || selected || attempt==1)break;
        }
    }
    return true;
}
}
