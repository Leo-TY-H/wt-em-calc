#pragma once
#include "radar_observation_source.h"
#include "radar_support_trig.h"
namespace wt_sensor {
struct RadarGroundSetup {float values[16];};
// 144144420: analytical ground preparation. Constants at146ca4f7c,
//146ca4e28,14734f510,14734f50c,1472ab0a0 and1472c7340 come from this binary.
// This function reads old/new TRANSMITTER samples. The sampled quadrature
//144140320 and analytical evaluator144144700 are different consumers.
inline RadarReturnStatus radar_ground_setup(const unsigned char* mode,const RadarObservationSamples& samples,
        bool fused,RadarGroundSetup& output){
    if(mode[0x3c]!=1)return RadarReturnStatus::rejected;RadarGroundSetup out;float* q=out.values;
    auto p=[&](unsigned at){return radar_return_float(mode,at);};const float* old=samples.old_transmitter;const float* current=samples.new_transmitter;
    float azimuth=p(0x60)+p(0x10),elevation=p(0x78)+p(0x28);q[2]=(elevation+azimuth)*.25f;q[3]=((p(0x70)+p(0x58))*(p(0x20)+p(8)))*.25f;q[4]=p(0x134);
    float lower=smax(smin(old[10],current[10])-current[15],5.f),upper=smax(smax(old[10],current[10])-current[15],5.f);
    float horizon=__builtin_sqrtf((-72123288649728.f-upper*upper)+(8492543.f+upper)*(8492543.f+upper));q[12]=lower;q[15]=horizon;
    auto axis=[&](const float* frame,unsigned at){float horizontal_squared=frame[2]*frame[2]+frame[0]*frame[0],square=frame[1]*frame[1]+horizontal_squared;
        q[at]=__builtin_sqrtf(horizontal_squared);q[at+1]=frame[1];q[at+2]=square>4.e-19f?1.f/square:0.f;
    };axis(old,6);axis(current,9);
    float old_angle=game_atan2(q[7],q[6]),angle=game_atan2(q[10],q[9]);q[5]=angle;q[0]=azimuth;q[1]=elevation*.5f;
    float sine;if(!radar_scalar_trig(smin(old_angle,angle)-q[1],false,fused,sine))return RadarReturnStatus::dependency;
    sine=smin(sine,-9.999999747378752e-5f);float low=magnitude(sine)>4.e-19f?(-lower)/sine:-0.f;q[13]=smin(low,horizon);
    if(!radar_scalar_trig(smax(old_angle,angle)+q[1],false,fused,sine))return RadarReturnStatus::dependency;
    sine=smin(sine,-9.999999747378752e-5f);float high=magnitude(sine)>4.e-19f?(-upper)/sine:-0.f;q[14]=smin(high,horizon);
    output=out;return RadarReturnStatus::accepted;
}
}
