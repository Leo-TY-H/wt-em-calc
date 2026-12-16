// Scripted key sequences through the command path (slice 1). Prints one line per event.
#include "cm_core.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
using namespace wt_cm_core;
int main(int argc,char** argv){
    // saab_jas39c common weapons: two other guns, then six dispensers (20,20,20,20,6,6) on
    // one slider whose range is the first dispenser's 20. Second argument: slider value.
    int value=argc>2?std::atoi(argv[2]):slider_default(20);const int capacity[6]={20,20,20,20,6,6};GunLoad loads[6];
    for(unsigned j=0;j<6;++j)if(!core_slider_gun(loads[j],2+j,capacity[j],1,value,20))return 1;
    for(unsigned j=0;j<6;++j)std::printf("dispenser %u: %d flares, %d chaff of %d\n",j,loads[j].count[0],loads[j].groups>1?loads[j].count[1]:0,capacity[j]);
    Core core;float step=0.02083333395421505f;core_start(core,loads,6,step);
    const char* script=argc>1?argv[1]:"R.R.T.B.RRR.TT.R";  // one character per tick: R flare, T chaff, B both, . none
    unsigned n=static_cast<unsigned>(std::strlen(script));
    for(unsigned k=0;k<n;++k){
        char ch=script[k];unsigned bits=ch=='R'?1u:ch=='T'?2u:ch=='B'?3u:0u;unsigned tick=k+1;
        int status=core_tick_command(core,tick,bits,10.f+tick*step);
        std::printf("tick %2u key %c",tick,ch);
        for(unsigned e=0;e<core.event_count;++e){const auto& v=core.events[e];
            if(v.kind==1)std::printf(" | gate fires, new channels %u, passes %u",v.value,v.extra);
            else std::printf(" | gun %u group %u admitted, pending %u",v.gun,v.extra,v.value);
        }
        if(status)std::printf(" | dependency %d",status);
        std::printf("\n");
    }
    for(unsigned j=0;j<core.gun_count;++j)std::printf("gun %u: pending %u active %u queue %u\n",j,core.guns[j].select.pending528,core.guns[j].admit.active52a,core.guns[j].queue.count);
    return 0;
}
