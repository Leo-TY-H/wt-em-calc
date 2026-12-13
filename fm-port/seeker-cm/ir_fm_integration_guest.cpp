#include "ir_fm_integration_guest.h"
using namespace wt_sensor;
static IrFmGuestResourceBridge* ir_fm_resources=nullptr;
void ir_fm_integration_bind_resources(IrFmGuestResourceBridge* bridge){ir_fm_resources=bridge;}
bool ir_fm_integration_resource_dispatch(u64 owner,u64 slot,u64 argument,PyVal& result){
    if(!ir_fm_resources)return false;
    IrFmResourceStatus status=IrFmResourceStatus::unhandled;
    if(slot==0){CmWeaponMassResult value{};status=ir_fm_resource_mass(ir_fm_resources->resources,owner,value);
        if(status==IrFmResourceStatus::ok){for(unsigned j=0;j<3;++j)wr_f32(argument+j*4,value.position[j]);result=pv_float(value.mass);}}
    else if(slot==8){float value=0.f;status=ir_fm_resource_drag(ir_fm_resources->resources,owner,value);if(status==IrFmResourceStatus::ok)result=pv_float(value);}
    else if(slot==0x30){status=ir_fm_resource_update(ir_fm_resources->resources,owner,unsigned(argument));if(status==IrFmResourceStatus::ok)result=pv_none();}
    if(status==IrFmResourceStatus::dependency)rt_skip("Current CM resource callback has an unavailable loaded/runtime input",slot==8?0x1413ef900ull:0x1413ef750ull);
    return status==IrFmResourceStatus::ok;
}
bool ir_fm_integration_publish_resources(IrFmGuestResourceBridge& bridge,u64 fm,
        const unsigned long long* ordered,unsigned count){
    if((count && !ordered) || (bridge.resources.count && !bridge.resources.entries))return false;
    u64 back=rd_u64(fm+8);if(!back || back>fm)return false;
    //Frozen first_resource_list_03539880, current equivalent14101cbb0:
    //interface+1080 in the frozen guest, +1070 in current game layout.
    u64 controller=rd_u64(fm-back+0x1080);if(!controller)return false;
    u64 old_list=rd_u64(controller+0x308);unsigned old_count=rd_u32(controller+0x318);
    unsigned retained=0;
    for(unsigned j=0;j<count;++j){
        if(retained<old_count && ordered[j]==rd_u64(old_list+u64(retained)*8)){++retained;continue;}
        if(!ir_fm_resource_find(bridge.resources,ordered[j]))return false;
    }
    if(retained!=old_count)return false;
    if(bridge.controller && bridge.controller!=controller)return false;
    if(count>bridge.capacity){u64 bytes=u64(count)*8;bridge.list=bridge.list?mem_reallocate(bridge.list,bytes):mem_allocate(bytes);bridge.capacity=count;}
    for(unsigned j=0;j<count;++j)wr_u64(bridge.list+u64(j)*8,ordered[j]);
    wr_u64(controller+0x308,bridge.list);wr_u32(controller+0x318,count);bridge.controller=controller;
    return true;
}
void ir_fm_integration_reserve_rows(u64 descriptor,unsigned required){
    //Current1404a03f0, frozen140495870. The caller always supplies resize=true.
    //Guest allocation is an explicit service: realloc succeeds or traps, and
    //in-place capacity-only resize is declined, following the original fallback.
    unsigned count=rd_u32(descriptor+0x10);if(!required || required<count)
        rt_skip("CM resource reserve would discard existing native rows",0x1431a06f0ull);
    u64 old=rd_u64(descriptor),bytes=u64(required)*36;
    if(count && !old)rt_skip("CM resource row descriptor has count without storage",0x1404a03f0ull);
    u64 pointer;
    if(old && count)pointer=mem_reallocate(old,bytes);
    else{if(old)mem_free(old);pointer=mem_allocate(bytes);}
    wr_u64(descriptor,pointer);wr_u32(descriptor+0x14,required);
}
