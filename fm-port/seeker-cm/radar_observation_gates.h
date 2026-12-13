#pragma once
#include "radar_support_math.h"
namespace wt_sensor {
struct RadarChannelProperties {
    unsigned char present,reserved[3];
    float minimum,period,maximum,signal_width_min,width,reference_width,reference_multiplier,leak;
};
struct RadarGateProperties {
    RadarChannelProperties distance,doppler;
    unsigned char absolute_doppler,beam_relative_doppler,reserved4a[2];
    float zero_notch_half,beam_notch_half,beam_notch_elevation,doppler_to_distance,distance_to_doppler;
    unsigned char angular,reserved61[3];float resolution,inverse_resolution;
};
static_assert(sizeof(RadarChannelProperties)==36 && sizeof(RadarGateProperties)==108,"Native gate property layout");
struct RadarChannelSignal {float start,end,width,center,center_window,adaptive_width_cap;};
struct RadarExcludedInterval {float low,high;};
struct RadarChannelResult {float gain,reference_gain,value;};
enum class RadarGateStatus {accepted,rejected,math_dependency};
// 14413cd70..14413d249. Channel acceptance is not target detection. On native
// rejection the already computed channel fields remain published. A missing
// math implementation returns a separate dependency without partial output.
inline RadarGateStatus radar_channel_gain(const RadarChannelProperties& p,const RadarChannelSignal& signal,
        const RadarExcludedInterval* exclusions,unsigned exclusion_count,bool use_reference,RadarChannelResult& output){
    RadarChannelResult out{0.f,0.f,signal.end};
    if(!p.present){out.gain=1.f;output=out;return RadarGateStatus::accepted;}
    float start,end;
    if(!radar_fmod(signal.start,p.period,start) || !radar_fmod(signal.end,p.period,end))return RadarGateStatus::math_dependency;
    float lower=smin(end,start),upper=smax(start,end);
    float inverse=magnitude(signal.width)>4.e-19f?1.f/signal.width:0.f;
    float cycles=__builtin_ceilf(signal.width/p.period),gate=p.width;
    if(!(gate>0.f)){
        if(p.period<=signal.width){lower=p.minimum;upper=p.maximum;}
        else{lower=smax(lower-.5f*signal.width,p.minimum);upper=smin(upper+.5f*signal.width,p.maximum);}
        float total;
        if(!exclusion_count){
            float overlap=smin(smax(0.f,upper-lower),signal.width);
            total=(signal.width-overlap)*p.leak+overlap;
        }else{
            total=0.f;float previous=p.minimum;
            for(unsigned j=0;j<=exclusion_count;++j){
                float stop=j<exclusion_count?exclusions[j].low:p.maximum;
                float next=j<exclusion_count?exclusions[j].high:p.maximum;
                float overlap=smin(smax(smin(stop,upper)-smax(previous,lower),0.f),signal.width);
                total=(total+overlap)+(signal.width-overlap)*p.leak;previous=next;
            }
        }
        out.gain=(inverse*cycles)*total;output=out;return RadarGateStatus::accepted;
    }
    float width=smin(signal.adaptive_width_cap,signal.width),value=end;
    if(p.period<=signal.width){
        lower=p.minimum;upper=p.maximum;
        if(!radar_fmod(end-lower,upper-lower,value))return RadarGateStatus::math_dependency;
        value=value+lower;
    }else{lower=lower-.5f*signal.width;upper=upper+.5f*signal.width;}
    gate=smax(gate,width);float center=signal.center;
    if(signal.center_window>0.f){
        float half=signal.center_window*.5f,high=half+center,low=center-half;
        if(lower<high && low<upper)center=smin(smax(low,(start+end)*.5f),high);
    }
    float high=center+gate*.5f,low=center-gate*.5f,total;
    if(!exclusion_count){
        low=smax(smin(smax(low,p.minimum),p.maximum),lower);
        high=smin(smin(p.maximum,upper),smax(high,p.minimum));
        float overlap=smin(smax(0.f,high-low),signal.width);
        total=(signal.width-overlap)*p.leak+overlap;
    }else{
        low=smin(smax(low,p.minimum),p.maximum);high=smin(smax(high,p.minimum),p.maximum);
        total=0.f;float previous=p.minimum;
        for(unsigned j=0;j<=exclusion_count;++j){
            float stop=j<exclusion_count?exclusions[j].low:p.maximum;
            float next=j<exclusion_count?exclusions[j].high:p.maximum;
            float lo=smax(smax(previous,low),lower),hi=smin(smin(stop,high),upper);
            float overlap=smin(smax(hi-lo,0.f),signal.width);
            total=(total+overlap)+(signal.width-overlap)*p.leak;previous=next;
        }
    }
    float scale=inverse*cycles;out.gain=total*scale;out.value=value;
    if(p.reference_multiplier>.0010000000474974513f && p.reference_multiplier<.9990000128746033f && use_reference){
        float lo=smax(smin(smax(center-p.reference_width*.5f,p.minimum),p.maximum),lower);
        float hi=smin(smin(upper,p.maximum),smax(p.reference_width*.5f+center,p.minimum));
        float overlap=hi-lo,reference=(signal.width-overlap)*p.leak+overlap;
        if(reference<0.f){output=out;return RadarGateStatus::rejected;}
        reference=smin(reference,signal.width);float difference=smax(reference-total,0.f);
        out.reference_gain=(p.reference_multiplier*scale)*difference;
    }
    output=out;return RadarGateStatus::accepted;
}
struct RadarGateSignal {
    RadarChannelSignal distance,doppler;
    float start_angles[2],end_angles[2],angular_width[2],angular_window[2];
    float main_beam_speed,elevation_sine;bool use_reference;
};
struct RadarGateResult {float gain,reference_gain,distance,doppler;};
// Complete numerical 14413d810..14413de1c (profiling callbacks excluded).
// Preserve the original notch overlap INTERSECTION and array insertion order;
// replacing it with a conventional interval union changes game behavior.
inline RadarGateStatus radar_return_gates(const RadarGateProperties& p,const RadarGateSignal& signal,RadarGateResult& output){
    RadarChannelSignal distance=signal.distance,doppler=signal.doppler;
    distance.start=p.doppler_to_distance*signal.doppler.start+signal.distance.start;
    distance.end=p.doppler_to_distance*signal.doppler.end+signal.distance.end;
    RadarChannelResult d,v;auto dr=radar_channel_gain(p.distance,distance,nullptr,0,signal.use_reference,d);
    if(dr==RadarGateStatus::math_dependency)return dr;
    float beam=signal.main_beam_speed;
    if(p.beam_relative_doppler){doppler.start=doppler.start-beam;doppler.end=doppler.end-beam;doppler.center=doppler.center-beam;}
    float sign=doppler.end>0.f?1.f:doppler.end<0.f?-1.f:0.f;
    if(p.absolute_doppler==1){doppler.start=magnitude(doppler.start);doppler.end=magnitude(doppler.end);doppler.center=magnitude(doppler.center);}
    RadarExcludedInterval holes[2];unsigned count=0;
    if(p.zero_notch_half>0.f)holes[count++]={-p.zero_notch_half,p.zero_notch_half};
    if(p.beam_notch_half>0.f && signal.elevation_sine<p.beam_notch_elevation){
        float center=p.beam_relative_doppler?0.f:beam,lo=center-p.beam_notch_half,hi=p.beam_notch_half+center;
        if(count){float upper=smin(holes[0].high,hi),lower=smax(holes[0].low,lo);if(upper>lower){count=0;lo=lower;hi=upper;}}
        holes[count++]={lo,hi};
    }
    doppler.start=signal.distance.start*p.distance_to_doppler+doppler.start;
    doppler.end=signal.distance.end*p.distance_to_doppler+doppler.end;
    auto vr=radar_channel_gain(p.doppler,doppler,holes,count,signal.use_reference,v);
    if(vr==RadarGateStatus::math_dependency)return vr;
    if(p.absolute_doppler)v.value=sign*v.value;
    if(p.beam_relative_doppler)v.value=v.value+beam;
    float angular=1.f;
    if(p.angular&1){
        float overlaps[2];
        for(unsigned j=0;j<2;++j){
            float half=signal.angular_width[j]*.5f,low=signal.angular_window[j]*-.5f,high=signal.angular_window[j]*.5f;
            float start=smin(signal.start_angles[j]+half,high)-smax(signal.start_angles[j]-half,low);
            float end=smin(signal.end_angles[j]+half,high)-smax(signal.end_angles[j]-half,low);
            overlaps[j]=smax(end,start);
            if(overlaps[j]<0.f)return RadarGateStatus::rejected;
        }
        float area=signal.angular_width[1]*signal.angular_width[0];angular=0.f;
        if(magnitude(area)>4.e-19f){
            float count_y=__builtin_floorf(overlaps[1]*p.inverse_resolution),count_x=__builtin_floorf(overlaps[0]*p.inverse_resolution);
            angular=((p.resolution*p.resolution)*count_y)*count_x/area;
        }
    }
    if(dr!=RadarGateStatus::accepted || vr!=RadarGateStatus::accepted)return RadarGateStatus::rejected;
    float reference=smax(d.reference_gain,v.reference_gain);
    if(d.reference_gain>4.e-19f && v.reference_gain>4.e-19f)reference=v.reference_gain*d.reference_gain;
    output={(angular*d.gain)*v.gain,reference,d.value,v.value};return RadarGateStatus::accepted;
}
}
