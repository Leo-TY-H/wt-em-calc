#pragma once
#include "cm_loadout_count.h"
namespace wt_sensor {
struct CmReleaseNotifyGroup {
 int32_t remaining84,cartridge94;uint16_t cursor88;
 const float* entry1c;uint32_t entry_count;
};
struct CmReleaseNotifyState {
 int16_t synchronized2c0;uint8_t current_group62c;
 float reload648,reload650;
};
struct CmReleaseNotifyInputs {
 bool owner_present;uint8_t owner58,selected_group;
 const CmReleaseNotifyGroup* groups;uint32_t group_count;
 const float* reload_table38a0;uint32_t reload_table38b0;
 bool pool_present,controller_present;int32_t gun24;
 uint32_t controller_count1d8;const int16_t* controller_slot15a;
 uint32_t pool_index20,gun_index10;
};
//Full numeric/control1413deea0..1413df111, launcher virtual+108. The caller
//141439410 executes this when packetbyte0 bits1 and20 are clear. Group counts
//are deliberately not decremented here: the separate firing completion owns
//them. Native clock, reload-duration and pool methods are explicit services.
template<class Services> inline bool cm_release_notify(CmReleaseNotifyState& s,
        const CmReleaseNotifyInputs& p,Services& services){
 if(s.synchronized2c0>0)--s.synchronized2c0;
 if(p.owner_present&&p.owner58==1){
  uint32_t group=p.selected_group;
  if(group>=p.group_count)group=s.current_group62c;
  if(group>=p.group_count||!p.groups)return false;
  const CmReleaseNotifyGroup& g=p.groups[group];
  if(g.cartridge94>0){
   int32_t remaining=cm_count_signed(uint32_t(g.remaining84)-1u),quotient,remainder;
   if(!cm_count_divide(remaining,g.cartridge94,quotient,remainder))return false;
   if(!remainder){
    float owner_rate;if(!services.owner_slot4d0(owner_rate))return false;
    double native_clock;if(!services.current_clock(native_clock))return false;
    float now=float(native_clock),duration;
    if(!services.reload_duration_1413df120(now,owner_rate,false,true,duration))return false;
    s.reload648=duration+now;s.reload650=now;
    if(!remaining){
     if(s.current_group62c>=p.group_count)return false;
     const CmReleaseNotifyGroup& current=p.groups[s.current_group62c];
     uint32_t divisor=current.entry_count>=2?current.entry_count:1;
     uint32_t index=uint32_t(current.cursor88)%divisor;
     float coefficient;
     if(!p.reload_table38b0)coefficient=10.f; //1472ab004, bits41200000
     else{
      if(!p.reload_table38a0||!current.entry1c||index>=current.entry_count)return false;
      float query=current.entry1c[index];uint32_t row=0;
      float threshold=p.reload_table38a0[0];coefficient=0.f;
      if(query>threshold){
       while(row+1<p.reload_table38b0){
        ++row;threshold=p.reload_table38a0[row*2];
        if(!(query>threshold)){coefficient=p.reload_table38a0[row*2-1];break;}
       }
       if(row+1==p.reload_table38b0&&query>threshold)coefficient=p.reload_table38a0[row*2+1];
      }
      // UCOMISS/JBE on the first comparison accepts unordered; JA on the
      //second rejects unordered, so NaN selects the current row's value.
      if(!(threshold>query))coefficient=p.reload_table38a0[row*2+1];
     }
     s.reload648=coefficient*float(g.cartridge94)+s.reload648;
    }
   }
  }
 }
 if(p.pool_present){
  if(!p.owner_present)return false;
  int32_t slot=-1;
  if(p.controller_present&&p.gun24>=0&&uint32_t(p.gun24)<p.controller_count1d8){
   if(!p.controller_slot15a)return false;slot=p.controller_slot15a[p.gun24];
  }
  if(!services.pool_slot8(p.pool_index20,p.gun_index10,slot,1u))return false;
 }
 return true;
}
} //namespace wt_sensor
