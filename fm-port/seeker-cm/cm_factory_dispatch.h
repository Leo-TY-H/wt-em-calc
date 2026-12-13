#pragma once
#include "cm_factory_image.h"
#include "launch_record.h"
namespace wt_sensor {
struct CmDispatchRegistryRow {short slot;unsigned packed_generation;};
struct CmDispatchInputs {
 unsigned long long allocator148036120,empty_string_key;
 unsigned owner_entity88;const CmDispatchRegistryRow* registry_rows;
 unsigned registry_size148037658,registry_capacity148037640;
 unsigned char gun478,context68,context48;
};
struct CmDispatchScratch {
 //The native parent leaves padding and wrapper+0 untouched before child calls.
 //Caller supplies their preimages; they are not secretly zero-initialized.
 unsigned char record[0xf8],wrapper[0x30],packet[20],event[28];
};
inline void cm_dispatch_wrapper_initialize(unsigned char* wrapper,unsigned long long empty_string_key){
 cm_image_store(wrapper,8,0x0000ffff00000000ull);cm_image_store(wrapper,0x10,static_cast<unsigned short>(1));
 wrapper[0x12]=255;cm_image_store(wrapper,0x18,0ull);cm_image_store(wrapper,0x20,empty_string_key);cm_image_store(wrapper,0x28,0ull);
}
inline void cm_dispatch_event_initialize(unsigned char* packet){
 cm_image_store(packet,0,0x500u);cm_image_store(packet,4,static_cast<unsigned short>(0xff00));
 cm_image_store(packet,8,0u);cm_image_store(packet,12,0ull); //+6/+7 deliberately preserved.
}
inline bool cm_dispatch_owner_live(const CmDispatchInputs& p){
 unsigned index=p.owner_entity88>>10;
 if(index>=p.registry_size148037658||index>=p.registry_capacity148037640||!p.registry_rows)return false;
 const auto& r=p.registry_rows[index];return !(((r.packed_generation>>8)^p.owner_entity88)&0x3ffu)&&r.slot!=-1;
}
//1414377e0..141437b80: the semantic native result is its low return byte.
//Child services bind14143bec0, owner+408 (freshfactory/record_setup),
//14143bee0,1431017f0,1405ee490 and143386740 at these actual call sites.
template<class Services> inline bool cm_factory_dispatch(const CmDispatchInputs& p,
        CmDispatchScratch& scratch,unsigned char& result,Services& services){
 initialize_launch_record(scratch.record,p.allocator148036120);
 if(!services.handler_slot20(scratch.record))return false;
 cm_dispatch_wrapper_initialize(scratch.wrapper,p.empty_string_key);
 unsigned char code=2;
 if(!p.gun478){
  if(!services.owner_slot408(scratch.wrapper,scratch.record,code))return false;
  if(code){
   if(!scratch.wrapper[0x10]){
    if(!services.wrapper_release_143386740(scratch.wrapper))return false;
    scratch.wrapper[0x10]=1;
   }
   if(code==1){
    result=1;
    if(!services.wrapper_release_143386740(scratch.wrapper))return false;
    const unsigned cleanup_offsets[]={0xb8u,0x98u,0x78u};
    for(unsigned start:cleanup_offsets)if(cm_image_load<int>(scratch.record,start)<0)
     if(!services.allocator_slot40(cm_image_load<unsigned long long>(scratch.record,start+0x18),cm_image_load<unsigned long long>(scratch.record,start+0x10)))return false;
    return true;
   }
  }
 }
 cm_dispatch_event_initialize(scratch.packet);
 if(!services.handler_slot28(scratch.record,scratch.packet))return false;
 scratch.packet[5]=(p.context68||(scratch.packet[0]&4u))?p.context48:255;
 cm_image_store(scratch.event,0,0x1001c7ce29ccbull);__builtin_memcpy(scratch.event+8,scratch.packet,20);
 unsigned owner_index=p.owner_entity88>>10;
 if(owner_index<p.registry_size148037658&&owner_index<p.registry_capacity148037640&&!p.registry_rows)return false;
 if(cm_dispatch_owner_live(p))if(!services.event_1431017f0(p.owner_entity88,scratch.event))return false;
 if(code!=2)if(!services.publish_1405ee490(scratch.event,scratch.wrapper))return false;
 if(!scratch.wrapper[0x10]){
  if(!services.unconsumed_wrapper_144103ae0())return false;
  if(!scratch.wrapper[0x10]){
   if(!services.wrapper_release_143386740(scratch.wrapper))return false;
   scratch.wrapper[0x10]=1;
  }
 }
 result=code;
 if(!services.wrapper_release_143386740(scratch.wrapper))return false;
 const unsigned cleanup_offsets[]={0xb8u,0x98u,0x78u};
 for(unsigned start:cleanup_offsets)if(cm_image_load<int>(scratch.record,start)<0)
  if(!services.allocator_slot40(cm_image_load<unsigned long long>(scratch.record,start+0x18),cm_image_load<unsigned long long>(scratch.record,start+0x10)))return false;
 return true;
}
} //namespace wt_sensor
