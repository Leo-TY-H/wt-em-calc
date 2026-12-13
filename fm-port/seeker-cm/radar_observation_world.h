#pragma once
#include "radar_observation_result.h"
#include "radar_support_illumination.h"
#include "ir_world_grid.h"
namespace wt_sensor {
struct RadarObservationSamples {float old_transmitter[16],new_transmitter[16],old_receiver[16],new_receiver[16];float old_time,time;};
struct RadarObservationPacket {
    const unsigned char* mode;const RadarGateProperties* gates;const unsigned* masks;unsigned mask_count;
    const RadarObservationSamples* samples;RadarReturnControls controls;int part;
    bool sidelobes,multipath,ground_clutter;float signal_multiplier;
    unsigned observer_index=0;bool observer_index_present=false;
};
struct RadarObservationWorldSettings {
    unsigned char group_collector,option4,option6,ground,sidelobes,multipath,use_reference;
    unsigned context_identity,radar_mask0,radar_mask1,additional_count,intercept_masks[6],additional_source_mask;
    const unsigned* additional_masks;const float* query_cosines;unsigned query_cosine_count;
};
struct RadarObservationWorldBindings {
    IrWorldGridServices world;IrWorldVector sources;void* context;
    RadarAggregateSample* samples;unsigned sample_capacity;
    unsigned* masks;unsigned mask_capacity;
    unsigned (*target_return)(void*,const IrWorldSource&,const RadarObservationPacket&,RadarReturnVisibility&,RadarReturn&,RadarAggregateTarget&,RadarReturnStatus&);
    unsigned (*clutter)(void*,const RadarObservationPacket&,float,float,float,RadarAggregateClutter&);
    unsigned (*source_id)(void*,unsigned long long,int&);
    unsigned (*source_position)(void*,unsigned long long,float,float*);
    // Current1405fa4f0 caller: world origin/time/family are in query; source
    // strength and minimum sensitivity retain the current multiplication order.
    unsigned (*additional_sources)(void*,const IrSceneQuery&,unsigned,float,float,IrWorldVector&);
};
inline void radar_observer_sample(const float* frame,const float* velocity,float* output){
    __builtin_memcpy(output,frame,48);__builtin_memcpy(output+12,velocity,12);output[15]=0.f;
}
struct RadarObservationAggregateServices {
    RadarObservationWorldBindings& bindings;const RadarObservationPacket& packet;
    RadarReturnStatus target_return(unsigned index,RadarReturnVisibility& visibility,RadarReturn& out,RadarAggregateTarget& target){
        if(!bindings.target_return)return RadarReturnStatus::dependency;RadarReturnStatus status;
        if(bindings.target_return(bindings.context,bindings.sources.data[index],packet,visibility,out,target,status))return RadarReturnStatus::dependency;return status;
    }
    bool clutter(float threshold,float range,float closure,RadarAggregateClutter& out){return bindings.clutter && !bindings.clutter(bindings.context,packet,threshold,range,closure,out);}
    bool source_id(unsigned long long source,int& id){return bindings.source_id && !bindings.source_id(bindings.context,source,id);}
    bool source_position(unsigned long long source,float time,float* p){return bindings.source_position && !bindings.source_position(bindings.context,source,time,p);}
};
// Current collector arm144155d87..1441568xx, selected by global147b2466e==1.
// The legacy associated-group/single-source arms are separate; their absence
// returns dependency instead of silently switching selection policy.
inline bool radar_observation_current(const RadarSeekerProperties& p,unsigned channel,RadarTrackingState& state,
        const RadarBodyFrame& old_body,const RadarBodyFrame& body,const RadarIllumination& source,int part,bool collect,
        const RadarObservationWorldSettings& settings,RadarObservationWorldBindings& bindings,
        RadarObservationResult& output,RadarReportBuffer& reported){
    if(channel>=p.mode_count)return false;const auto* prefix=p.mode_image[channel];const auto* mode=prefix+4;
    if(mode[0x3c]==1 && !source.available)return radar_observation_without_source(p,channel,state,output,reported);
    if(settings.group_collector!=1 || !settings.query_cosines || settings.query_cosine_count<=channel)return false;
    float old_receiver[12],receiver[12];optical_frame(old_body.quaternion,state.shared.angles,old_body.position,old_receiver);optical_frame(body.quaternion,state.shared.angles,body.position,receiver);
    RadarObservationSamples samples{};samples.old_time=old_body.time;samples.time=body.time;
    radar_observer_sample(old_receiver,old_body.velocity,samples.old_receiver);radar_observer_sample(receiver,body.velocity,samples.new_receiver);
    const float* transmitter=mode[0x3c]==1?source.frame:receiver;const float* transmitter_velocity=mode[0x3c]==1?source.velocity:body.velocity;
    radar_observer_sample(transmitter,transmitter_velocity,samples.old_transmitter);radar_observer_sample(transmitter,transmitter_velocity,samples.new_transmitter);
    unsigned mode_mask=radar_property_word(mode,0x128),mask_count=0;
    if(p.family==1){
        if(settings.additional_count && !settings.additional_masks)return false;mask_count=2+settings.additional_count;
        if(mask_count<2 || mask_count>bindings.mask_capacity || !bindings.masks)return false;
        bindings.masks[0]=settings.radar_mask0|mode_mask;bindings.masks[1]=settings.radar_mask1|mode_mask;
        for(unsigned j=0;j<settings.additional_count;++j)bindings.masks[2+j]=mode_mask|settings.additional_masks[j];
    }else if(p.family==2){
        mask_count=2;if(bindings.mask_capacity<2 || !bindings.masks)return false;unsigned first=mode_mask;
        for(unsigned j=0;j<5;++j)first|=settings.intercept_masks[j];bindings.masks[0]=first;bindings.masks[1]=first|settings.intercept_masks[5];
    }
    IrSceneQuery query{};for(unsigned j=0;j<3;++j){query.origin[j]=body.position[j];query.axis[j]=receiver[j];}
    query.cosine=settings.query_cosines[channel];query.maximum=radar_property_float(mode,0x10c);query.time=body.time;query.family=p.family;query.context_identity=settings.context_identity;
    query.selection_flags=0x60u+(p.ground_as_target?0x1cu:0u)+unsigned(p.aircraft_as_target)*2u;
    query.option4=settings.option4;query.option5=1;query.option6=settings.option6;query.target_radius_min=p.target_radius_squared;
    bindings.sources.count=0;bool found=false;IrWorldSource cached;
    if(state.associated_id!=-1 && ir_world_lookup(unsigned(state.associated_id),bindings.world.sources,cached,found))return false;
    if(!found){if(ir_world_enumerate(query,bindings.sources,bindings.world))return false;}
    else{bool accepted;if(ir_world_cached_eligible(unsigned(state.associated_id),query,bindings.world.sources,accepted))return false;if(accepted && ir_world_append(cached,bindings.sources,bindings.world))return false;}
    float receiver_gain=radar_property_float(mode,0x84),sensitivity=0.f;
    if(magnitude(receiver_gain)>4.e-19f)sensitivity=(radar_property_float(mode,0x88)*.5f)/receiver_gain;
    if(p.family==1)for(unsigned j=0;j<mask_count;++j)if(settings.additional_source_mask&bindings.masks[j]){
        float strength=radar_property_float(mode,0x34)*radar_property_float(mode,0x38);
        if(!bindings.additional_sources || bindings.additional_sources(bindings.context,query,bindings.masks[j],strength,sensitivity,bindings.sources))return false;
    }
    RadarGateProperties gates;__builtin_memcpy(&gates,prefix+0x154,108);
    RadarObservationPacket packet{mode,&gates,bindings.masks,mask_count,&samples,{},part,settings.sidelobes!=0,settings.multipath!=0,prefix[0]!=0 && settings.ground!=0,.5f};
    packet.observer_index=settings.context_identity;packet.observer_index_present=true;
    packet.controls.distance[0]=state.range;packet.controls.doppler[0]=state.closure;packet.controls.use_reference=settings.use_reference!=0;
    RadarReturnVisibility seen{state.visibility_valid,state.visibility_clear,{state.reserved52[0],state.reserved52[1]},state.visibility_weight};unsigned char was_visible=seen.valid;
    RadarAggregate aggregate{};RadarObservationAggregateServices services{bindings,packet};
    RadarAggregateSettings aggregation{.5f,radar_property_float(mode,0x88),gates.distance.width,gates.doppler.width,packet.ground_clutter,mode[0x3c]==1,false};
    auto result=radar_aggregate_returns(bindings.sources.count,receiver,aggregation,bindings.samples,bindings.sample_capacity,seen,aggregate,services);
    if(result==RadarReturnStatus::dependency)return false;
    RadarTrackingState next=state;next.visibility_valid=seen.valid;next.visibility_clear=seen.clear;next.visibility_weight=seen.weight;
    if(!radar_observation_result(p,channel,next,body,aggregate,result==RadarReturnStatus::accepted,RadarAssociationPath::group,was_visible,collect,output,reported,services))return false;
    state=next;return true;
}
}
