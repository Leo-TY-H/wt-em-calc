#pragma once
#include "radar_observation_machine.h"
#include "radar_observation_return.h"
namespace wt_sensor {
struct RadarGroundScratch {unsigned char stack[8192],query[320],result[52];radar_lift::Region regions[512];};
// Full current sampled quadrature, generated from144140320 and1434ef7f0.
// The supplied regions must contain actual initialized game globals and curve
// rows. No PE-zero defaults are substituted. Profiler callbacks are outside this
// numerical interface; their initialized tags/disabled tracing are explicit.
inline RadarReturnStatus radar_sampled_ground(const unsigned char* mode,const RadarGateProperties& gates,
        const unsigned char* query,const radar_lift::Region* globals,unsigned global_count,bool fused,
        RadarGroundScratch& scratch,unsigned long long instruction_limit,unsigned long long& instructions,RadarReturn& output){
    using namespace radar_lift;unsigned constants=append_constants(scratch.regions,512);
    if(!constants || global_count>512-constants-5)return RadarReturnStatus::dependency;
    unsigned count=constants;for(unsigned j=0;j<global_count;++j)scratch.regions[count++]=globals[j];
    __builtin_memset(scratch.stack,0,sizeof(scratch.stack));__builtin_memcpy(scratch.query,query,320);__builtin_memcpy(scratch.result,&output,52);
    U64 props=0x100000,gate=0x101000;__builtin_memcpy(scratch.query+0x100,&props,8);__builtin_memcpy(scratch.query+0x108,&gate,8);
    scratch.regions[count++]={props,const_cast<unsigned char*>(mode),336,false};scratch.regions[count++]={gate,reinterpret_cast<unsigned char*>(const_cast<RadarGateProperties*>(&gates)),108,false};
    scratch.regions[count++]={0x102000,scratch.query,320,true};scratch.regions[count++]={0x103000,scratch.result,52,true};scratch.regions[count++]={0x200000,scratch.stack,unsigned(sizeof(scratch.stack)),true};
    Machine machine;machine.regions=scratch.regions;machine.region_count=count;machine.fused=fused;machine.instruction_limit=instruction_limit;machine.g[1]=0x102000;machine.g[2]=0x103000;machine.g[4]=0x201ff8;
    bool completed=sampled_ground(machine);instructions=machine.instructions;if(!completed || machine.failed)return RadarReturnStatus::dependency;
    __builtin_memcpy(&output,scratch.result,52);return (machine.g[0]&255)?RadarReturnStatus::accepted:RadarReturnStatus::rejected;
}
}
