#pragma once
#include <stdint.h>
#include <limits.h>

namespace wt_sensor {
// Current141466ba0..141466cfe, inside14145ed70. Count allocation is done
// only for the first projectile in a group; later pattern entries keep it.
struct CmLoadoutCountInput {
 int32_t remaining,requested,cartridge,replicas;
 uint32_t group_initial,group_remaining;
 uint8_t later_pattern_entry,params1a,params1b,owner1542;
 uint8_t owner_f98_present,owner_f98_1d8,world_f3,group_enabled;
 int32_t owner_f98_780;
};
struct CmLoadoutCountOutput { int32_t remaining;uint32_t initial,count; };
inline int32_t cm_count_signed(uint32_t v) {
 return v<=uint32_t(INT32_MAX)?int32_t(v):-1-int32_t(~v);
}
inline bool cm_count_divide(int32_t a,int32_t b,int32_t& q,int32_t& r) {
 // Native IDIV faults are dependencies, never silently clamped to a valid count.
 if(!b||(a==INT32_MIN&&b==-1))return false;
 q=a/b;r=a%b;return true;
}
//14145ed70, selected-row count block starting141465887. The parent has already
//selected the matching weapon/modification row; retain its authored uint16
//quantity and the1414a9450 normalization ratio. A missing row gives−1.
inline int32_t cm_loadout_requested(bool row_present,bool enabled,
        uint8_t params1b,bool any_nonempty_rows_have_quantity,
        int32_t available,uint16_t row_quantity,int32_t cartridge,int32_t ratio) {
 if(!row_present)return -1;
 if(!enabled)return 0;
 if(!((params1b|uint8_t(any_nonempty_rows_have_quantity))&1))return available;
 return cm_count_signed(uint32_t(row_quantity)*uint32_t(cartridge)*uint32_t(ratio));
}
inline bool cm_loadout_count(const CmLoadoutCountInput& in,CmLoadoutCountOutput& out) {
 out={in.remaining,in.group_initial,in.group_remaining};
 if(in.later_pattern_entry&1)return true;
 int32_t selected=0,remaining=in.remaining;
 if(remaining>=0) {
  selected=remaining;
  if(!in.params1a) {
   int32_t available=remaining;
   if(remaining>in.cartridge) {
    int32_t q,r;if(!cm_count_divide(remaining,in.cartridge,q,r))return false;
    available=cm_count_signed(uint32_t(remaining)-uint32_t(r));
   }
   selected=in.requested;
   if(uint32_t(in.replicas)>=2) {
    int32_t q,r;if(!cm_count_divide(in.requested,in.replicas,q,r))return false;
    int32_t cq,cr;if(!cm_count_divide(q,in.cartridge,cq,cr))return false;
    uint32_t rounded=uint32_t(cq)+uint32_t(cr!=0&&cm_count_signed(uint32_t(q)^uint32_t(in.cartridge))>=0);
    selected=cm_count_signed(rounded*uint32_t(in.cartridge));
   }
   if(available<selected)selected=available;
  }
  remaining=cm_count_signed(uint32_t(remaining)-uint32_t(selected));
  if(remaining<=0)remaining=0;
 }
 if(!selected&&in.params1b) {
  if(!in.owner1542&&(!in.owner_f98_present||(in.owner_f98_1d8&0x80)||
      (in.owner_f98_780!=7&&in.owner_f98_780!=6&&in.owner_f98_780!=8)||!(in.world_f3&1)))
   selected=in.group_enabled?-1:0;
 }
 out={remaining,uint32_t(selected),uint32_t(selected)};return true;
}
} // namespace wt_sensor
