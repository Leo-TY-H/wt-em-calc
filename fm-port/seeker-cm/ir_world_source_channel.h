#pragma once
namespace wt_sensor {
struct IrWorldSourceDevices {const unsigned long long* keys;unsigned count;};
//14067e2f0..14067e6de. Services expose actual registry/linked-owner/device state.
// resolved(root,offset,in_place,...) refreshes generations as native: root+848
// mutates its handle, whereas the four2e0..310 handles are copied before refresh.
// Every linked device receives the call; neither duplicate owners nor device
// order may be normalized. Mutations participate in the enclosing transaction.
template<class Services> inline unsigned ir_world_assign_source_channel(unsigned owner_index,
        unsigned source_tag,bool flag,Services& services){
    unsigned long long owner=0;bool present=false;
    if(!services.owner(owner_index,owner,present))return 2;if(!present)return 0;
    unsigned long long root=0;bool linked=false;
    if(!services.linked(owner,root,linked))return 2;
    auto dispatch=[&](unsigned long long unit)->unsigned{
        IrWorldSourceDevices devices{};if(!services.devices(unit,devices) || (devices.count && !devices.keys))return 2;
        for(unsigned j=0;j<devices.count;++j)if(!services.assign(devices.keys[j],source_tag,flag))return 2;
        return 0;
    };
    if(!linked)return dispatch(owner);
    unsigned long long unit=0;unsigned char active=0;
    if(!services.resolved(root,0x848,true,unit,active,present))return 2;
    if(present){unsigned status=dispatch(unit);if(status)return status;}
    const unsigned offsets[4]={0x2e0,0x2f0,0x300,0x310};
    for(unsigned j=0;j<4;++j){if(!services.resolved(root,offsets[j],false,unit,active,present))return 2;
        if(present && active==1){unsigned status=dispatch(unit);if(status)return status;}}
    return 0;
}
//14067b740 prefix selects the root pointer. The following ECS component gate
// remains the actual generation/component lookup; it may clear this pointer.
struct IrWorldLinkedOwnerInputs {
    unsigned owner88,linked_ids[4];unsigned char flag_a84,active1542;
    unsigned long long root_f98,root_fa0;
};
inline unsigned long long ir_world_linked_owner_candidate(const IrWorldLinkedOwnerInputs& state){
    bool use_fa0=state.flag_a84!=0;
    if(!use_fa0 && state.root_fa0)for(unsigned j=0;j<4;++j)if(state.linked_ids[j]==state.owner88){use_fa0=true;break;}
    if(use_fa0 && state.active1542!=1)return 0;
    return use_fa0?state.root_fa0:state.root_f98;
}
}
