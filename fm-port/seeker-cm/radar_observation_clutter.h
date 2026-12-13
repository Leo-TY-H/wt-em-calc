#pragma once
#include "radar_observation_sampled.h"
#include "radar_observation_world.h"
namespace wt_sensor {
// 144145740 ground call preparation. The missile observer1441557d0 writes
// aggregate packet+170=1 at14415677f/144156e08/1441574ae, which
// forces144140320 even when the Doppler channel is absent. Analytical ground
// is therefore not substituted anywhere in this missile-observation adapter.
inline void radar_missile_ground_query(const RadarObservationPacket& packet,float threshold,float range,float closure,unsigned char* output){
    __builtin_memset(output,0,320);const auto& s=*packet.samples;
    __builtin_memcpy(output,s.old_transmitter,64);__builtin_memcpy(output+0x40,s.new_transmitter,64);__builtin_memcpy(output+0x80,s.old_receiver,64);__builtin_memcpy(output+0xc0,s.new_receiver,64);
    __builtin_memcpy(output+0x110,packet.controls.distance,12);__builtin_memcpy(output+0x11c,packet.controls.doppler,12);__builtin_memcpy(output+0x128,packet.controls.angular,8);
    __builtin_memcpy(output+0x110,&range,4);float range_window=packet.gates->doppler.present==1 && packet.gates->distance.present?1000000.f:0.f; //1472b74c0
    __builtin_memcpy(output+0x114,&range_window,4);__builtin_memcpy(output+0x11c,&closure,4);float zero=0.f;__builtin_memcpy(output+0x120,&zero,4);__builtin_memcpy(output+0x130,&threshold,4);
    output[0x138]=packet.sidelobes;output[0x139]=packet.multipath;
}
inline bool radar_missile_clutter(const RadarObservationPacket& packet,float threshold,float range,float closure,
        const radar_lift::Region* globals,unsigned global_count,bool fused,RadarGroundScratch& scratch,
        unsigned long long instruction_limit,unsigned long long& instructions,RadarAggregateClutter& output){
    unsigned char query[320];radar_missile_ground_query(packet,threshold,range,closure,query);RadarReturn value{};value.source_tag=-1;
    auto status=radar_sampled_ground(packet.mode,*packet.gates,query,globals,global_count,fused,scratch,instruction_limit,instructions,value);
    if(status==RadarReturnStatus::dependency)return false;RadarAggregateClutter out{};out.accepted=status==RadarReturnStatus::accepted;
    out.strength=value.values[0];out.reference=value.values[1];for(unsigned j=0;j<3;++j)out.direction[j]=value.values[3+j];out.range=value.values[8];out.closure=value.values[10];output=out;return true;
}
}
