#pragma once
#include "seeker_designation.h"
namespace wt_sensor {
// 2.61.0.69: mode records start at properties+14, stride 1c0. Axis fields
// below are absolute offsets in the containing seeker-properties object for
// channel zero: distance 168/16c/174/17c, Doppler 18c/190/198/1a0.
struct RadarTrackingAxis {
    unsigned char present,reserved[3];
    float minimum,maximum,width,alpha,beta,limit[2],limit_timeout,unambiguous,signal_width_min;
};
struct RadarTrackingProperties {
    SharedProperties shared;RadarTrackingAxis distance,doppler;
};
struct RadarTrackingState {
    SharedState shared;
    float gap;unsigned char rejected,range_valid,reserved26[2];
    float range,range_rate;unsigned char closure_valid,reserved31[3];
    float closure,closure_rate;int associated_id;unsigned channel;
    int target_id;float target_value,visibility_time;
    unsigned char visibility_valid,visibility_clear,reserved52[2];float visibility_weight;
};
static_assert(sizeof(RadarTrackingAxis)==44 && sizeof(RadarTrackingProperties)==124,"Radar property interface");
static_assert(sizeof(RadarTrackingState)==0x58,"Current defined radar state prefix");
struct RadarTrackingOutput {float angles[2],angular_rate[3];};
enum class RadarTrackingResult {accepted,rejected,math_dependency};
// Exact normal-value power helper, plus the positive-zero branch at
// 146c6ec40..146c6eceb. Unsupported library domains stay explicit.
struct RadarTrackingMath {
    bool fused=false;
    bool power(float base,float exponent,float& output){
        if((fbits(base)&0x7fffffffu)==0 && exponent>0.f && !(fbits(base)&0x80000000u)){
            output=0.f;return true;
        }
        return game_power(base,exponent,output,fused);
    }
    bool measure(const SharedProperties& p,const float* q,const float* measurement,SharedState& state,float dt,bool authored){
        return shared_measure(p,q,measurement,state,dt,false,authored);
    }
};
inline float radar_axis_clamp(float value,const RadarTrackingAxis& axis){
    float half=axis.width*.5f,upper=axis.maximum-half,lower=half+axis.minimum;
    return smin(smax(lower,value),upper);
}
template<class Math> inline bool radar_filter_coefficients(const RadarTrackingAxis& axis,float interval,
                                                         Math& math,float& alpha,float& beta){
    float n=smin(48.f*interval,10.f);
    if(!(n>0.f)){alpha=1.f;beta=1.f;return true;}
    float value;
    if(!math.power(1.f-axis.alpha,n,value))return false;
    alpha=1.f-value;n=n*n;
    if(!math.power(1.f-axis.beta,n,value))return false;
    beta=1.f-value;return true;
}
// Complete numerical 144157ee0..1441584cb. Property coefficient addresses:
// distance 3a8/3ac/3b0/3b4/3b8, Doppler 3bc/3c0/3c4/3c8/3cc.
// A numerical rejection sets +24 and leaves the numeric channels/output
// untouched. Angular rejection may still update shared head/filter state.
// A missing math implementation publishes no state or output changes.
template<class Math> inline RadarTrackingResult radar_tracking_measure(
        const RadarTrackingProperties& p,RadarTrackingState& state,const float* quaternion,
        const float* measurement,float range_measurement,float closure_measurement,float dt,float limit_age,
        unsigned char include_gap_after_reject,bool authored_rate,RadarTrackingOutput& output,Math& math){
    RadarTrackingState next=state;
    bool rewind=((state.rejected^1u)|include_gap_after_reject)&1u;
    float interval=(rewind?state.gap:0.f)+dt;
    float range=state.range,range_rate=state.range_rate;
    float closure=state.closure,closure_rate=state.closure_rate;
    if(p.distance.present==1){
        const auto& a=p.distance;
        if(rewind)range=range-range_rate*state.gap;
        float measured=smax(range_measurement,a.minimum),alpha,beta;
        if(!radar_filter_coefficients(a,interval,math,alpha,beta))return RadarTrackingResult::math_dependency;
        measured=smin(measured,a.maximum);
        float predicted=range+range_rate*interval,residual=measured-predicted;
        float inverse=magnitude(interval)>4.e-19f?1.f/interval:0.f;
        float change=(inverse*beta)*residual;
        if(limit_age>=a.limit_timeout){
            float weight=smin(1.f,state.gap),limit=(a.limit[1]-a.limit[0])*weight+a.limit[0];limit=limit*interval;
            if(magnitude(change)>=limit || magnitude(change+range_rate)>=2147440000.f){state.rejected=1;return RadarTrackingResult::rejected;}
        }
        range_rate=change+range_rate;
        range=radar_axis_clamp(alpha*residual+predicted,a);
    }
    if(p.doppler.present==1){
        const auto& a=p.doppler;
        if(rewind)closure=closure-closure_rate*state.gap;
        float alpha,beta;
        if(!radar_filter_coefficients(a,interval,math,alpha,beta))return RadarTrackingResult::math_dependency;
        float measured=smin(smax(closure_measurement,a.minimum),a.maximum);
        float inverse=magnitude(interval)>4.e-19f?1.f/interval:0.f;
        float predicted=closure+interval*closure_rate,residual=measured-predicted;
        float change=(inverse*beta)*residual;
        if(limit_age>=a.limit_timeout){
            if(magnitude(change)>=interval*2147440000.f){state.rejected=1;return RadarTrackingResult::rejected;}
            float weight=smin(state.gap,1.f),limit=weight*(a.limit[1]-a.limit[0])+a.limit[0];
            if(magnitude(change+closure_rate)>=limit){state.rejected=1;return RadarTrackingResult::rejected;}
        }
        closure_rate=change+closure_rate;
        closure=radar_axis_clamp(alpha*residual+predicted,a);
    }
    if(!math.measure(p.shared,quaternion,measurement,next.shared,dt,authored_rate)){
        state.shared=next.shared;state.rejected=1;return RadarTrackingResult::rejected;
    }
    if(p.distance.present==1){next.range_valid=1;next.range=range;next.range_rate=range_rate;}
    if(p.doppler.present==1){next.closure_valid=1;next.closure=closure;next.closure_rate=closure_rate;}
    next.rejected=0;state=next;
    for(unsigned j=0;j<2;++j)output.angles[j]=state.shared.angles[j];
    for(unsigned j=0;j<3;++j)output.angular_rate[j]=state.shared.rate[j];
    return RadarTrackingResult::accepted;
}
// Complete coast 1441584d0..1441585de. Both channels advance even when absent.
inline void radar_tracking_coast(const RadarTrackingProperties& p,RadarTrackingState& state,
        const float* quaternion,float dt,bool authored_rate,RadarTrackingOutput& output){
    state.range=dt*state.range_rate+state.range;
    if(p.distance.present==1 && state.range_valid)state.range=radar_axis_clamp(state.range,p.distance);
    state.closure=state.closure_rate*dt+state.closure;
    if(p.doppler.present==1 && state.closure_valid)state.closure=radar_axis_clamp(state.closure,p.doppler);
    shared_update(p.shared,quaternion,nullptr,state.shared,dt,false,authored_rate,true);
    for(unsigned j=0;j<2;++j)output.angles[j]=state.shared.angles[j];
    for(unsigned j=0;j<3;++j)output.angular_rate[j]=state.shared.rate[j];
}
}
