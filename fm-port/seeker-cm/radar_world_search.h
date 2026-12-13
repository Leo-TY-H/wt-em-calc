#pragma once
#include "radar_support_illumination.h"
namespace wt_sensor {
struct RadarSearchTrial {float range,closure,score;};
struct RadarSearchOccupancy {unsigned long long range[16],closure[16];};
struct RadarSearchAxes {unsigned char range_present,closure_present;float range_minimum,closure_minimum,range_width,closure_width,range_search_half,closure_search_half;};
struct RadarSearchTarget {float position[3],velocity[3];};
struct RadarSearchGeometry {RadarBodyFrame receiver;RadarIllumination provider;float direction[3],cone_cosine;};
enum class RadarSearchStatus {candidate,excluded,dependency};
// The current mode7 range/Doppler trial generation14415a60a..14415ab1f.
// Input targets must arrive in1405fb4f0 native broadphase order. Occupancy is
// per scan-angle and channel, and is marked BEFORE deciding whether a trial is
// redundant. This deliberately is not a target-distance/strength sort.
inline RadarSearchStatus radar_search_trial(const RadarSearchAxes& axes,const RadarTrackingState& state,
        const RadarSearchGeometry& frame,const RadarSearchTarget& target,RadarSearchOccupancy& occupancy,RadarSearchTrial& output){
    float receiver_delta[3],provider_delta[3],baseline[3];
    for(unsigned j=0;j<3;++j){receiver_delta[j]=target.position[j]-frame.receiver.position[j];provider_delta[j]=target.position[j]-frame.provider.frame[9+j];baseline[j]=frame.receiver.position[j]-frame.provider.frame[9+j];}
    float receiver_square=(receiver_delta[2]*receiver_delta[2]+receiver_delta[1]*receiver_delta[1])+receiver_delta[0]*receiver_delta[0];
    float alignment=(frame.direction[2]*receiver_delta[2]+frame.direction[1]*receiver_delta[1])+receiver_delta[0]*frame.direction[0];
    if(!(frame.cone_cosine*frame.cone_cosine*receiver_square<=magnitude(alignment)*alignment))return RadarSearchStatus::excluded;
    float provider_square=(provider_delta[2]*provider_delta[2]+provider_delta[1]*provider_delta[1])+provider_delta[0]*provider_delta[0];
    float baseline_length=__builtin_sqrtf((baseline[0]*baseline[0]+baseline[2]*baseline[2])+baseline[1]*baseline[1]);
    float receiver_length=__builtin_sqrtf(receiver_square),provider_length=__builtin_sqrtf(provider_square),score=0.f,range=0.f,closure=0.f;
    if(axes.range_present==1){
        range=((provider_length-baseline_length)+receiver_length)*.5f;
        if(state.range_valid==1){float difference=magnitude(range-state.range);if(axes.range_search_half<difference)return RadarSearchStatus::excluded;float normalized=difference/axes.range_search_half;score=normalized*normalized;}
    }
    if(axes.closure_present==1){
        float receiver_direction[3],provider_direction[3];
        for(unsigned j=0;j<3;++j){receiver_direction[j]=receiver_length>1.e-9f?receiver_delta[j]*(1.f/receiver_length):frame.direction[j];provider_direction[j]=provider_length>1.e-9f?provider_delta[j]*(1.f/provider_length):frame.provider.frame[j];}
        float inverse=baseline_length>4.e-19f?1.f/baseline_length:0.f;
        float baseline_speed=(((frame.receiver.velocity[1]-frame.provider.velocity[1])*baseline[1]+(frame.receiver.velocity[2]-frame.provider.velocity[2])*baseline[2])+(frame.receiver.velocity[0]-frame.provider.velocity[0])*baseline[0])*inverse;
        float rx=(frame.receiver.velocity[0]-target.velocity[0])*receiver_direction[0],rz=(frame.receiver.velocity[2]-target.velocity[2])*receiver_direction[2],tz=(frame.provider.velocity[2]-target.velocity[2])*provider_direction[2];
        float ry=(frame.receiver.velocity[1]-target.velocity[1])*receiver_direction[1],tx=(frame.provider.velocity[0]-target.velocity[0])*provider_direction[0],ty=(frame.provider.velocity[1]-target.velocity[1])*provider_direction[1];
        closure=((((((rx+rz)+tz)+baseline_speed)+ry)+tx)+ty)*.5f;
        if(state.closure_valid==1){float difference=magnitude(closure-state.closure);if(axes.closure_search_half<difference)return RadarSearchStatus::excluded;float normalized=difference/axes.closure_search_half;score=score+normalized*normalized;}
    }
    bool occupied_range=true,occupied_closure=true,force_append=false;
    auto bin=[](float value,float minimum,float width){float inverse=magnitude(width*.5f)>4.e-19f?2.f/width:0.f;return ir_cvtt_word(__builtin_floorf((value-minimum)*inverse+.5f));};
    if(axes.range_present){unsigned index=bin(range,axes.range_minimum,axes.range_width);if(index<1024){auto mask=1ull<<(index&63);occupied_range=(occupancy.range[index>>6]&mask)!=0;occupancy.range[index>>6]|=mask;}else occupied_range=false;}
    if(axes.closure_present){unsigned index=bin(closure,axes.closure_minimum,axes.closure_width);if(index<1024){auto mask=1ull<<(index&63);occupied_closure=(occupancy.closure[index>>6]&mask)!=0;occupancy.closure[index>>6]|=mask;}else force_append=true;}
    if(!force_append && occupied_range && occupied_closure)return RadarSearchStatus::excluded;
    output={range,closure,score};return RadarSearchStatus::candidate;
}
// Trials must next pass through radar_search_sort in radar_world_sort.h before
// observation; its current14415bd80 equal-score order is observable behavior.
}
