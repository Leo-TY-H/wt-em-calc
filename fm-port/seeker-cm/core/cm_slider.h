#pragma once
// The hangar's flare/chaff slider -> what each dispenser is loaded with
// (specs/recovery-cm-slider.md). One slider serves every dispenser that uses the same
// launcher file. Counts come from cm_loadout_count, the checked port of the loader's
// count block 141466ba0..141466cfe.
#include "../cm_loadout_count.h"
namespace wt_cm_core {
struct SliderLoad {int groups;int count[2];};   // ammunition groups in row order
// unitbulletsmanager.nut validateBulletsCount: both halves start unset, so the first gets
// total/2 (integer division) and the second the rest.
inline int slider_default(int maximum){return maximum/2;}
// changeBulletsCount for a pair: clamp to 0..maximum; the other half gets the rest.
inline int slider_clamp(int value,int maximum){return value<0?0:value>maximum?maximum:value;}
// `maximum` is the capacity of the first dispenser of this launcher, which the hangar
// uses for all of them. `capacity` is this dispenser's own.
inline bool slider_load(int value,int maximum,int capacity,SliderLoad& out){
    value=slider_clamp(value,maximum);const int row[2]={value,maximum-value};
    out=SliderLoad{0,{0,0}};int remaining=capacity;const bool any=maximum>0;
    for(int k=0;k<2;++k){
        if(k && row[k]==0)break;                // the loader stops at a following row of count 0
        wt_sensor::CmLoadoutCountInput in{};in.remaining=remaining;in.cartridge=1;in.replicas=1;in.group_enabled=1;
        in.requested=wt_sensor::cm_loadout_requested(true,true,0,any,remaining,static_cast<uint16_t>(row[k]),1,1);
        wt_sensor::CmLoadoutCountOutput result;if(!wt_sensor::cm_loadout_count(in,result))return false;
        out.count[k]=wt_sensor::cm_count_signed(result.count);remaining=result.remaining;out.groups=k+1;
    }
    return true;
}
}
