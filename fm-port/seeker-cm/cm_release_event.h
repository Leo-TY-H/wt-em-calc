#pragma once
#include "cm_release_notify.h"
#include "launch_record.h"
namespace wt_sensor {
enum class CmLaunchClass:unsigned {rocket,bomb,torpedo,payload};
struct CmLaunchClassFlags {bool bombGun,torpedoGun,boosterGun,airDropGun,fuelTankGun,undercarriageGun;};
//141437680: ordered typed bool getters. Caller resolves their absent=false
//defaults. All current CM use the final146d9ebc8 Rocket handler.
inline CmLaunchClass cm_launch_class(const CmLaunchClassFlags& f){
 if(f.bombGun)return CmLaunchClass::bomb;
 if(f.torpedoGun)return CmLaunchClass::torpedo;
 if(f.boosterGun||f.airDropGun||f.fuelTankGun||f.undercarriageGun)return CmLaunchClass::payload;
 return CmLaunchClass::rocket;
}
inline void cm_rocket_launch_record(const LaunchRecordInputs& p,u32& shared_seed,unsigned char* record){
 build_launch_record(p,shared_seed,record);record[0x49]=1; //14143bec0..14143bed6
}
struct CmReleaseEventState {int launcher31c;};
struct CmReleaseEventInputs {
 bool world2dba,network_present,world2dbd;unsigned char network60;
 unsigned owner90,owner94;int owner3258;
 bool component_f98_present;unsigned char component_f98_1d8;
 unsigned long long component_f98_b8;
 unsigned short owner_kind8c,owner_handle8;unsigned char owner60;
 unsigned owner_entity88;
 bool native_rocket_gun,property4a0_present;
 bool auto_guided245c;unsigned group_count;const unsigned* entry_counts;
};
//CurrentCM path of141439410. Optional telemetry and ECS publications retain
//their places in the sequence. The RocketProps vtable146d9f428+20 is native
//false leaf1400ec570: the gun animation-stamp branch therefore cannot execute
//for the current CM class. Guidance+160 must also be native null, as checked
//by the supplied selected-property service before excluding its re-fire path.
template<class Services> inline bool cm_release_event(CmReleaseEventState& state,
        const CmReleaseEventInputs& p,const unsigned char* packet,Services& services){
 if(!packet)return false;
 unsigned char original_flags=packet[0],token=packet[2];unsigned group=token>>4;
 if(p.world2dba&&p.network_present&&p.world2dbd&&p.network60==1){
  bool skip;
  if(!(p.owner90&0x100u))skip=!p.component_f98_present||(p.component_f98_1d8&0x80);
  else skip=(p.owner94&0x8001u)==0x8001u&&p.owner3258!=0;
  if(!skip){
   if(!p.component_f98_present)return false;
   unsigned short detail;__builtin_memcpy(&detail,packet+3,2);
   if(!services.network_shot_0xaedb0bb2(p.component_f98_b8,unsigned(p.owner_handle8)&0x7ffu,p.owner60,p.owner_kind8c,detail))return false;
  }
 }
 if(!(packet[0]&1u)){
  int index=packet[5]<128?int(packet[5]):int(packet[5])-256;
  if(index<0&&!services.launcher_slota8(index))return false;
  state.launcher31c=index;
  if(!services.owner_slot300())return false;
  if(!(original_flags&0x20u)&&!services.launcher_slot108(1u,group))return false;
  if(p.property4a0_present){
   bool animated;if(!services.property_slot20(animated))return false;
   if(animated)return false; //Differentclass requires the full native animation producer.
  }
  if(!services.owner_141017bb0(packet))return false;
 }
 if(!(original_flags&0x20u)){
  if(!services.model_availability_14144ee60())return false;
  if(p.owner_entity88&&!services.owner_event_0xc404a1fd(p.owner_entity88,0u))return false;
  if(p.auto_guided245c&&p.native_rocket_gun&&group<p.group_count){
   if(!p.entry_counts)return false;
   unsigned entry=token&15u;
   if(entry<p.entry_counts[group]){
    bool found,has_guidance;
    if(!services.selected_property_guidance(group,entry,found,has_guidance))return false;
    if(found&&has_guidance)return false; //Explicitguided re-fire dependency, absent forCM.
   }
  }
 }
 return true;
}
} // namespace wt_sensor
