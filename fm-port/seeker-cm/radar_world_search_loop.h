#pragma once
#include "radar_world_sort.h"
#include "radar_manager.h"
#include "ir_world_grid.h"
namespace wt_sensor {
struct RadarSearchBindings {
    IrWorldGridServices world;IrWorldVector sources;
    RadarSearchTrial* trials;unsigned trial_capacity;
    void* context;
    unsigned (*pose)(void*,const IrWorldSource&,float,RadarSearchTarget&);
    const float* channel_cosines;unsigned cosine_count;
    unsigned context_identity;unsigned char option4,option6;
};
// Connected native mode7 arm used by every currently installed radar definition:
// scanHalfSector <= min(receiver antenna half widths). Larger authored scanning
// needs the native angular trial producer and returns dependency here.
// This composes shared ID lookup, exact grid enumeration, source pose, occupancy,
// native sort and ordinary observation. No candidate geometry is substituted.
template<class Services> inline bool radar_search_current(const RadarSeekerProperties& p,RadarTrackingState& state,
        const RadarBodyFrame& old_frame,const RadarBodyFrame& body,const RadarIllumination& supplied_source,
        RadarSearchBindings& bindings,RadarObservationResult& output,RadarReportBuffer& reported,Services& services){
    if(!bindings.channel_cosines || bindings.cosine_count<p.mode_count || !bindings.pose)return false;
    RadarTrackingState next=state;RadarObservationResult observation{};RadarReportBuffer reports=reported;
    observation.target_id=-1;float direction[3];optical_boresight(body.quaternion,next.shared.angles,direction);
    for(unsigned channel=0;channel<p.mode_count;++channel){
        const unsigned char* mode=p.mode_image[channel];
        if(!(p.scan_half_sector<=smin(radar_property_float(mode,0x60),radar_property_float(mode,0x78))))return false;
        IrSceneQuery query{};for(unsigned j=0;j<3;++j){query.origin[j]=body.position[j];query.axis[j]=direction[j];}
        query.cosine=bindings.channel_cosines[channel];query.maximum=radar_property_float(mode,0x110);query.time=body.time;query.family=p.family;query.context_identity=bindings.context_identity;
        query.selection_flags=0x60u+(p.ground_as_target?0x1cu:0u)+unsigned(p.aircraft_as_target)*2u;query.option4=bindings.option4;query.option5=1;query.option6=bindings.option6;query.target_radius_min=p.target_radius_squared;
        bindings.sources.count=0;bool associated=false;IrWorldSource source;
        if(next.associated_id!=-1){
            if(ir_world_lookup(unsigned(next.associated_id),bindings.world.sources,source,associated))return false;
            if(associated){bool accepted=false;if(ir_world_cached_eligible(unsigned(next.associated_id),query,bindings.world.sources,accepted))return false;associated=accepted;}
        }
        if(associated){if(ir_world_append(source,bindings.sources,bindings.world))return false;}
        else if(ir_world_enumerate(query,bindings.sources,bindings.world))return false;
        if(bindings.sources.count>bindings.trial_capacity || (bindings.sources.count && !bindings.trials))return false;
        RadarSearchGeometry geometry{body,mode[0x40]==1?supplied_source:radar_own_illumination(body,next),{direction[0],direction[1],direction[2]},query.cosine};
        const auto& tracking=p.channels[channel].tracking;
        RadarSearchAxes axes{tracking.distance.present,tracking.doppler.present,tracking.distance.minimum,tracking.doppler.minimum,tracking.distance.width,tracking.doppler.width,p.range_search_half,p.closure_search_half};
        RadarSearchOccupancy occupancy{};unsigned count=0;float previous_range=next.range,previous_closure=next.closure;
        for(unsigned j=0;j<bindings.sources.count;++j){RadarSearchTarget target;if(bindings.pose(bindings.context,bindings.sources.data[j],body.time,target))return false;
            RadarSearchTrial trial;auto status=radar_search_trial(axes,next,geometry,target,occupancy,trial);if(status==RadarSearchStatus::dependency)return false;if(status==RadarSearchStatus::candidate)bindings.trials[count++]=trial;
        }
        radar_search_sort(bindings.trials,count);
        for(unsigned j=0;j<count;++j){
            next.visibility_valid=0;if(tracking.distance.present==1)next.range=bindings.trials[j].range;if(tracking.doppler.present==1)next.closure=bindings.trials[j].closure;
            if(!services.observe(channel,true,next,old_frame,body,observation,reports))return false;
            if(observation.available){
                if(tracking.distance.present==1)next.range_valid=1;if(tracking.doppler.present==1)next.closure_valid=1;
                if(p.use_target_id==1)next.associated_id=observation.target_id;
                for(unsigned k=0;k<3;++k)next.shared.direction[k]=direction[k];observation.channel=channel;
                state=next;output=observation;reported=reports;return true;
            }
        }
        next.range=previous_range;next.closure=previous_closure;
    }
    state=next;observation.available=false;output=observation;reported=reports;return true;
}
}
