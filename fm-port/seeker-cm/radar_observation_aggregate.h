#pragma once
#include "radar_observation_return.h"
namespace wt_sensor {
struct RadarAggregateSlot {unsigned long long source;float weight;unsigned reserved;};
struct RadarAggregate {
    unsigned team_mask;int source_tag;unsigned count,reserved;
    RadarAggregateSlot sources[16];float direction[3],angular_width[2],range,range_width,closure,closure_width,strength,clutter,reference,dimension;
};
static_assert(sizeof(RadarAggregate)==328,"Current aggregate prefix plus native alignment");
struct RadarAggregateTarget {unsigned long long source;unsigned side;};
struct RadarAggregateSample {float direction[3],range,closure,weight;};
struct RadarAggregateSettings {float signal_multiplier,minimum_signal,range_width_min,closure_width_min;bool ground_clutter,active,include_clutter;};
struct RadarAggregateClutter {bool accepted;float strength,reference,direction[3],range,closure;};
// 144145740: native reports the FIRST sixteen accepted sources, sorted by
// descending weight, with stable equal weights. It does not replace a reported
// source after reaching capacity. All accepted sources still affect tracking.
template<class Services> inline RadarReturnStatus radar_aggregate_returns(unsigned target_count,const float* receiver,
        const RadarAggregateSettings& p,RadarAggregateSample* samples,unsigned sample_capacity,
        RadarReturnVisibility& visibility,RadarAggregate& output,Services& services){
    if(target_count>sample_capacity)return RadarReturnStatus::dependency;
    RadarAggregate out=output;out.team_mask=0;out.source_tag=-1;
    if(out.count>16)return RadarReturnStatus::dependency;
    RadarReturnVisibility seen=visibility;unsigned char initial_valid=seen.valid;
    float sums[12]{},strongest=0.f;unsigned count=0;
    for(unsigned index=0;index<target_count;++index){
        RadarReturn value;RadarAggregateTarget target;RadarReturnVisibility local=seen;
        auto status=services.target_return(index,local,value,target);
        if(status==RadarReturnStatus::dependency)return status;
        if(((~local.valid|initial_valid)&1)==0){
            if(seen.valid!=1){seen.valid=1;seen.clear=1;seen.weight=1.f;}
            seen.clear=seen.clear&local.clear;seen.weight=smin(seen.weight,local.weight);
        }
        const float* v=value.values;sums[1]=sums[1]+v[1];
        if(status!=RadarReturnStatus::accepted)continue;
        out.team_mask|=unsigned(1)<<(target.side&31);
        if(out.count<16){unsigned slot=0;while(slot<out.count && !(out.sources[slot].weight<v[0]))++slot;
            for(unsigned k=out.count;k>slot;--k)out.sources[k]=out.sources[k-1];
            // Native leaves slot padding untouched after shifting it.
            out.sources[slot].source=target.source;out.sources[slot].weight=v[0];++out.count;
        }
        auto& sample=samples[count++];for(unsigned k=0;k<3;++k)sample.direction[k]=v[3+k];sample.range=v[8];sample.closure=v[10];sample.weight=v[0];
        for(unsigned k=0;k<12;++k)if(k!=1)sums[k]=sums[k]+v[k];
        if(strongest<v[0]){out.source_tag=value.source_tag;strongest=v[0];}
    }
    float clutter=0.f;
    if(p.ground_clutter && p.active){
        float inverse=magnitude(sums[0])>4.e-19f?1.f/sums[0]:0.f;RadarAggregateClutter ground;
        if(!services.clutter(p.signal_multiplier*sums[0],sums[8]*inverse,inverse*sums[10],ground))return RadarReturnStatus::dependency;
        if(ground.accepted){
            clutter=ground.strength;
            if(p.include_clutter){for(unsigned k=0;k<3;++k)sums[3+k]=sums[3+k]+ground.direction[k]*ground.strength;
                sums[8]=sums[8]+ground.range*ground.strength;sums[10]=sums[10]+ground.closure*ground.strength;sums[0]=sums[0]+ground.strength;clutter=0.f;
            }
            sums[1]=sums[1]+ground.reference;
        }
    }
    out.strength=sums[0];out.clutter=clutter;out.reference=sums[1];float noise=sums[1]+p.minimum_signal;
    if(!(noise<p.signal_multiplier*sums[0])){visibility=seen;output=out;return RadarReturnStatus::rejected;}
    float inverse=magnitude(sums[0])>4.e-19f?1.f/sums[0]:0.f;
    out.dimension=sums[2]*inverse;for(unsigned k=0;k<3;++k)out.direction[k]=sums[3+k]*inverse;
    out.angular_width[0]=sums[6]*inverse;out.angular_width[1]=sums[7]*inverse;
    out.range=sums[8]*inverse;out.range_width=smax(sums[9]*inverse,p.range_width_min);
    out.closure=sums[10]*inverse;out.closure_width=smax(sums[11]*inverse,p.closure_width_min);
    if(count>1){
        float deviations[5]{},lanes[5][4]{};unsigned grouped=count>=4?count&~3u:0;
        const float means[5]={out.direction[0],out.direction[1],out.direction[2],out.range,out.closure};
        for(unsigned j=0;j<grouped;++j){const auto& s=samples[j];float v[5]={s.direction[0],s.direction[1],s.direction[2],s.range,s.closure};
            for(unsigned axis=0;axis<5;++axis)lanes[axis][j&3]=lanes[axis][j&3]+magnitude(v[axis]-s.weight*means[axis]);
        }
        if(grouped)for(unsigned axis=0;axis<5;++axis)deviations[axis]=(lanes[axis][3]+lanes[axis][1])+(lanes[axis][2]+lanes[axis][0]);
        for(unsigned j=grouped;j<count;++j){const auto& s=samples[j];float v[5]={s.direction[0],s.direction[1],s.direction[2],s.range,s.closure};
            for(unsigned axis=0;axis<5;++axis)deviations[axis]=deviations[axis]+magnitude(v[axis]-s.weight*means[axis]);
        }
        float a=receiver[0],b=receiver[1],c=receiver[2],d=receiver[3],e=receiver[4],f=receiver[5],g=receiver[6],h=receiver[7],i=receiver[8];
        float ea=e*a,fb=f*b,cd=c*d,db=d*b,fa=f*a,ec=e*c;
        //14414616f..14414630b: each deviation is scaled by the inverse before its coefficient, and
        //both determinant halves add their last two products first.
        float determinant=1.f/((cd*h+(fb*g+ea*i))-(ec*g+(db*i+h*fa)));
        float scaled[3]={deviations[0]*inverse,deviations[1]*inverse,deviations[2]*inverse};
        float dy=magnitude((((g*b-h*a)*scaled[2]+(c*h-b*i)*scaled[0])+(i*a-c*g)*scaled[1])*determinant);
        float dz=magnitude((((ea-db)*scaled[2]+(fb-ec)*scaled[0])+(cd-fa)*scaled[1])*determinant);
        out.angular_width[0]=(dz+dz)+out.angular_width[0];out.angular_width[1]=(dy+dy)+out.angular_width[1];
        out.range_width=deviations[3]*inverse+out.range_width;out.closure_width=deviations[4]*inverse+out.closure_width;
    }
    for(unsigned j=0;j<out.count;++j)out.sources[j].weight=out.sources[j].weight*inverse;
    visibility=seen;output=out;return RadarReturnStatus::accepted;
}
// 144146640 chooses one source only after each source independently passes its
// reference/noise test. Its source_tag field is preserved, and several width
// fields intentionally retain the selected weighted return (not normalized).
template<class Services> inline RadarReturnStatus radar_aggregate_strongest(unsigned target_count,const RadarAggregateSettings& p,
        RadarReturnVisibility& visibility,RadarAggregate& output,Services& services){
    RadarAggregate out=output;RadarReturnVisibility seen=visibility;RadarReturn selected{};RadarAggregateTarget owner{};bool found=false;
    float strongest=0.f,reference=0.f,range=0.f,closure=0.f,direction[3]{},dimension=0.f;
    for(unsigned j=0;j<target_count;++j){RadarReturn value;RadarAggregateTarget target;auto status=services.target_return(j,seen,value,target);
        if(status==RadarReturnStatus::dependency)return status;if(status!=RadarReturnStatus::accepted)continue;
        float inverse=magnitude(value.values[0])>4.e-19f?1.f/value.values[0]:0.f;
        if(p.minimum_signal+value.values[1]<p.signal_multiplier*value.values[0] && strongest<value.values[0]){
            found=true;owner=target;selected=value;strongest=value.values[0];reference=value.values[1];range=inverse*value.values[8];closure=value.values[10]*inverse;
            for(unsigned k=0;k<3;++k)direction[k]=value.values[3+k]*inverse;dimension=value.values[2];
        }
    }
    float clutter=0.f;if(p.ground_clutter && p.active){RadarAggregateClutter ground;if(!services.clutter(p.signal_multiplier*strongest,range,closure,ground))return RadarReturnStatus::dependency;
        if(ground.accepted){clutter=ground.strength;reference=reference+ground.reference;}}
    if(!(p.minimum_signal+reference<p.signal_multiplier*strongest)){visibility=seen;return RadarReturnStatus::rejected;}
    if(found){out.team_mask=unsigned(1)<<(owner.side&31);if(out.count<16){out.sources[out.count].source=owner.source;out.sources[out.count].weight=1.f;++out.count;}}
    for(unsigned k=0;k<3;++k)out.direction[k]=direction[k];out.angular_width[0]=selected.values[6];out.angular_width[1]=selected.values[7];out.range=range;out.range_width=selected.values[9];out.closure=closure;out.closure_width=0.f;
    out.strength=strongest;out.clutter=clutter;out.reference=reference;out.dimension=dimension;visibility=seen;output=out;return RadarReturnStatus::accepted;
}
}
