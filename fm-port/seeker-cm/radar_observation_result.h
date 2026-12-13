#pragma once
#include "radar_observation_aggregate.h"
#include "radar_manager.h"
namespace wt_sensor {
enum class RadarAssociationPath {group,acquire_single,associated_group};
// 1441557d0 final SNR/width acceptance and target/report updates. The complete
// scene enumerator must select the path and supply its native aggregate. All
// source identities come from the original virtual+18 producer through Services.
template<class Services> inline bool radar_observation_result(const RadarSeekerProperties& p,unsigned channel,
        RadarTrackingState& state,const RadarBodyFrame& body,const RadarAggregate& aggregate,bool aggregate_accepted,
        RadarAssociationPath path,unsigned char previous_visibility,bool collect,
        RadarObservationResult& output,RadarReportBuffer& reported,Services& services){
    if(channel>=p.mode_count)return false;const unsigned char* mode=p.mode_image[channel]+4;
    const auto& d=p.channels[channel].tracking.distance;const auto& v=p.channels[channel].tracking.doppler;
    RadarTrackingState next=state;RadarObservationResult out{};out.target_id=-1;out.channel=channel;
    RadarReportBuffer reports=reported;reports.count=0;float twice=p.target_size_to_beam_max+p.target_size_to_beam_max;
    float width0=radar_return_float(mode,0x60)*twice,width1=twice*radar_return_float(mode,0x78);
    bool acceptable=aggregate_accepted && aggregate.angular_width[0]<width0 && aggregate.angular_width[1]<width1;
    if(path==RadarAssociationPath::acquire_single && !aggregate.count)acceptable=false;
    float denominator=(aggregate.reference+radar_return_float(mode,0x88))+aggregate.clutter;
    if(acceptable && magnitude(denominator)>4.e-19f)out.strength=(.5f*aggregate.strength)/denominator;
    if(path!=RadarAssociationPath::acquire_single && !previous_visibility && next.visibility_valid)next.visibility_time=body.time;
    out.available=out.strength>1.f;
    if(!out.available){
        out.measurement[0]=1.f;out.range=d.maximum;out.closure=v.maximum;
        if(next.gap>p.prolongation){next.target_value=-1.f;if(path!=RadarAssociationPath::associated_group)next.target_id=-1;}
    }else{
        if(!aggregate.count)return false;
        if(collect){unsigned n=aggregate.count<8?aggregate.count:8;for(unsigned j=0;j<n;++j){int id;if(!services.source_id(aggregate.sources[j].source,id))return false;reports.slots[j]={id,aggregate.sources[j].weight};++reports.count;}}
        // Current scalar inverse-quaternion grouping differs from several
        // older research ports: Y is (Zterm+Xterm)+Yterm.
        float x=body.quaternion[0],y=body.quaternion[1],z=body.quaternion[2],w=body.quaternion[3];
        float zx=x*(z+z),tw=-2.f*w,yz=(z+z)*y,xy=(x+x)*y,ww=(w*w+w*w)+(-1.f);
        const float* a=aggregate.direction;
        out.measurement[0]=((y*tw+zx)*a[2]+(xy-tw*z)*a[1])+((x*x+x*x)+ww)*a[0];
        out.measurement[1]=((yz-x*tw)*a[2]+(xy+tw*z)*a[0])+((y*y+y*y)+ww)*a[1];
        out.measurement[2]=(((z*z+z*z)+ww)*a[2]+(x*tw+yz)*a[1])+(zx-y*tw)*a[0];
        out.range=aggregate.range;out.closure=aggregate.closure;
        if(!services.source_id(aggregate.sources[0].source,out.target_id))return false;
        if(path==RadarAssociationPath::group){next.target_id=-1;next.target_value=aggregate.range;}
        else if(path==RadarAssociationPath::acquire_single){
            next.target_id=out.target_id;float point[3];if(!services.source_position(aggregate.sources[0].source,body.time,point))return false;
            float dx=point[0]-body.position[0],dy=point[1]-body.position[1],dz=point[2]-body.position[2];next.target_value=__builtin_sqrtf((dz*dz+dy*dy)+dx*dx);
        }else next.target_value=aggregate.range;
    }
    state=next;output=out;reported=reports;return true;
}
// Source-absent early exit144155892..1441558f9; the closure default deliberately
// uses the DISTANCE minimum, as the executable does. Keep the apparent quirk.
inline bool radar_observation_without_source(const RadarSeekerProperties& p,unsigned channel,RadarTrackingState& state,
        RadarObservationResult& output,RadarReportBuffer& reported){
    if(channel>=p.mode_count)return false;const auto& t=p.channels[channel].tracking;RadarObservationResult out{};
    out.measurement[0]=1.f;out.range=t.distance.signal_width_min*.5f+t.distance.minimum;out.closure=.5f*t.doppler.signal_width_min+t.distance.minimum;out.target_id=-1;out.channel=channel;
    state.target_id=-1;state.target_value=-1.f;reported.count=0;output=out;return true;
}
}
