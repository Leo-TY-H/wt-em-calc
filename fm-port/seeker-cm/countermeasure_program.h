#pragma once
#include "signature.h"
namespace wt_sensor {
struct CountermeasureProgram {float release_period,series_period;int series_count;};
struct CountermeasureProgramState {float release_timer,series_timer;int remaining;};
struct CountermeasureTrigger {u32 first,second;unsigned char request,flags,padding[2];};
// 140d70360..140d703ca. Player control calls this with dt, not wall time.
// A request is determined before the possible new-series reset. There is one
// request maximum per call, even when the step overruns several release periods.
inline bool countermeasure_program_step(CountermeasureProgramState& s,const CountermeasureProgram& p,float dt){
    s.release_timer=s.release_timer-dt;
    bool active=s.remaining>0;
    s.series_timer=s.series_timer-(active?0.f:dt);
    bool release=s.release_timer<=0.f && active;
    if(release){s.release_timer=s.release_timer+p.release_period;--s.remaining;}
    if(s.series_timer<0.f){s.remaining=p.series_count;s.release_timer=0.f;s.series_timer=p.series_period;}
    return release;
}
// Toggle's successful branch, 141601cc4..141601db4. Eligibility and native gun
// counts belong to the caller. The parent disables periodic mode when those
// prerequisites fail; it does not run this branch then.
inline void countermeasure_program_toggle(unsigned char& enabled,CountermeasureProgramState& s,const CountermeasureProgram& p){
    unsigned char previous=enabled;enabled^=1;
    if(previous){s.release_timer=-1.f;s.series_timer=-1.f;s.remaining=-1;}
    else{s.release_timer=0.f;s.series_timer=p.series_period;s.remaining=p.series_count;}
}
// 140d703d0..140d7042d. Tables 1472d73b8 and 1472d73c4 are [1,1,0], [1,0,1].
// Mode 0 selects both, mode 1 the first channel, mode 2 the second. Invalid mode
// preserves the channel bits but still sets the two request flags, as native.
inline void countermeasure_trigger(u32 mode,CountermeasureTrigger& t){
    if(mode<3){t.first=(t.first&~1u)|(mode!=2);t.second=(t.second&~1u)|(mode!=1);}
    t.request=1;t.flags|=1;
}
}
