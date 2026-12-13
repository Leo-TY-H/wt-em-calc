#pragma once
#include "radar_manager_flight.h"
#include "ir_manager.h"
namespace wt_sensor {
struct RadarManagerState {unsigned char bytes[0x178];};
struct RadarProviderPose {double position[3];float quaternion[4];};
struct RadarManagerContext {
    IrManagerContext common;unsigned char group_collector;float lag_limit;
    const IrWorldNoiseTables* noise;
};
struct RadarManagerServices {
    void* context;
    bool (*provider_ready)(void*);
    unsigned (*source_frame)(void*,const unsigned char*,const unsigned char*,float,RadarIllumination&);
    unsigned (*provider_pose)(void*,RadarProviderPose&);
    unsigned (*provider_velocity)(void*,double*);
    unsigned (*project)(void*,const IrInertialState&,const float*,const float*,const float*,const float*,float,IrInertialProjection&);
    unsigned (*navigation)(void*,const IrInertialProperties&,IrInertialState&,const IrInertialView&,const IrInertialUpdate&,const IrWorldNoiseTables*,float*,float*);
    unsigned (*seeker)(void*,const unsigned char*,RadarTrackingState&,const RadarBodyFrame&,const RadarBodyFrame&,unsigned,
                       const RadarDesignation&,const RadarIllumination&,int,float,bool,float,RadarModeOutput&);
    void (*orientation)(void*,const IrOrientationRequest&,float*,float*,bool&);
    void (*guidance)(void*,const IrGuidanceRequest&,float*);
    void (*propulsion)(void*,const IrPropulsionRequest&,float*);
};
inline bool radar_manager_provider_view(const RadarManagerContext& c,const RadarManagerServices& services,IrInertialView& view){
    if(!services.provider_pose || !services.provider_velocity)return false;
    RadarProviderPose first,second;double velocity[3];
    if(services.provider_pose(services.context,first) || services.provider_pose(services.context,second) || services.provider_velocity(services.context,velocity))return false;
    view.records=c.common.designations;view.count=c.common.designation_count;
    for(unsigned j=0;j<3;++j){view.origin[j]=float(first.position[j]);view.velocity[j]=float(velocity[j]);}
    __builtin_memcpy(view.quaternion,second.quaternion,16);return true;
}
// Complete145524c20 parent-owned choreography. Controller state begins+178
// and remains owned by the existing orientation/guidance/propulsion services.
// Service outputs are literal native child results; missing children fail.
// Guiding request.navigation is missile-minus-target closing velocity. It is
// passed unchanged to14550e570; the parent does not add missile velocity to it.
inline unsigned radar_manager_update(const unsigned char* flight,RadarManagerState& state,const RadarManagerContext& c,float age,const RadarManagerServices& services){
    if(!flight)return 2;RadarSeekerProperties p;if(!radar_properties_view(flight+0x80,0x408,p))return 2;
    RadarParentProperties parent;if(!radar_parent_properties_view(flight,0x80,parent))return 2;
    IrInertialProperties nav_properties;__builtin_memcpy(&nav_properties,flight+0x488,20);
    if(nav_properties.datalink==1 && nav_properties.keep_last>=2)return 2;
    if(c.common.designation_count && !c.common.designations)return 2;
    RadarManagerState work=state;auto* s=work.bytes;RadarTrackingState seeker;IrInertialState navigation;
    __builtin_memcpy(&seeker,s+0xe0,88);__builtin_memcpy(&navigation,s+0x148,44);
    if(seeker.channel>=p.mode_count)return 2;
    RadarParentPhase phase{image_word(s,0xd4),image_float(s,0xd8)};
    RadarBodyFrame previous,body;__builtin_memcpy(&previous,c.common.old_body,40);previous.time=c.common.old_body[13];__builtin_memcpy(&body,c.common.body,40);body.time=c.common.body[13];
    float dt=body.time-previous.time;bool tracking=false;__builtin_memset(s+0x60,0,8);image_word_set(s,0x80,0);
    if(!s[8]){image_float_set(s,0x50,0.f);__builtin_memset(s+0x58,0,8);}
    else{
        radar_phase_before_observation(parent,p.channels[0].tracking.shared.cosine_square,navigation,body.position,seeker.shared.direction,age,previous.time,body.time,phase);
        bool ready=false;if(c.common.provider_present){if(!services.provider_ready)return 2;ready=services.provider_ready(services.context);}
        RadarIllumination illumination;
        if(!p.semi_active)illumination=radar_own_illumination(body,seeker);
        else{if(!services.source_frame || services.source_frame(services.context,flight,s+0x148,body.time,illumination))return 2;}
        RadarDesignation designation{};bool use_navigation=ready && parent.inertial_navigation==1 && navigation.valid==1;
        if(use_navigation && phase.phase!=3){
            float origin[3];bool selected_origin=false;
            if(nav_properties.datalink==1){int index=ir_world_select_source(nav_properties.reconnect,nav_properties.channels_max,nav_properties.keep_last,navigation.source_tag,c.common.designations,c.common.designation_count,c.common.counters[0],c.common.counters[1],p.designation_mask);
                if(index>=0 && c.common.designations[index].bytes[2]==1){__builtin_memcpy(origin,c.common.designations[index].bytes+4,12);selected_origin=true;}}
            if(!selected_origin){RadarProviderPose pose;if(!services.provider_pose || services.provider_pose(services.context,pose))return 2;for(unsigned j=0;j<3;++j)origin[j]=float(pose.position[j]);}
            float provider_velocity[3];const float* reference_origin=body.position;const float* reference_velocity=body.velocity;
            if(p.semi_active){double velocity[3];if(!services.provider_velocity || services.provider_velocity(services.context,velocity))return 2;for(unsigned j=0;j<3;++j)provider_velocity[j]=float(velocity[j]);reference_origin=origin;reference_velocity=provider_velocity;}
            IrInertialProjection projected;
            if(services.project){if(services.project(services.context,navigation,body.position,body.velocity,reference_origin,reference_velocity,2147440000.f,projected))return 2;}
            else projected=ir_inertial_project(navigation,body.position,body.velocity,reference_origin,reference_velocity,2147440000.f);
            designation.present=projected.valid;radar_parent_body(body.quaternion,projected.direction,designation.direction);radar_parent_body(body.quaternion,projected.rate,designation.angular_rate);designation.range_valid=1;designation.range=projected.distance;designation.closure_valid=1;designation.closure=projected.closure;designation.target_id=seeker.associated_id;
        }
        RadarModeOutput observed{};__builtin_memcpy(&observed.reported,s+0x80,68);
        if(!services.seeker || services.seeker(services.context,flight+0x80,seeker,previous,body,radar_phase_mode(phase.phase),designation,illumination,ir_manager_signed(image_word(s,0xd0)),age,c.common.suppress,phase.change_time,observed))return 2;
        if(seeker.channel>=p.mode_count || observed.reported.count>8)return 2;tracking=observed.tracking;
        __builtin_memcpy(s+0x80,&observed.reported,68);float angles[2],rate[3];__builtin_memcpy(angles,observed.head.angles,8);__builtin_memcpy(rate,observed.head.angular_rate,12);
        if(use_navigation){const auto& distance=p.channels[seeker.channel].tracking.distance;
            if(!tracking || (seeker.gap<=.0010000000474974513f && (distance.present!=1 || !seeker.range_valid || distance.minimum*1.100000023841858f<=seeker.range))){
                IrInertialView view;if(!radar_manager_provider_view(c,services,view))return 2;IrInertialUpdate input{};__builtin_memcpy(input.origin,body.position,12);__builtin_memcpy(input.quaternion,body.quaternion,16);__builtin_memcpy(input.velocity,body.velocity,12);__builtin_memcpy(input.direction,seeker.shared.direction,12);__builtin_memcpy(input.angular_rate,seeker.shared.rate,12);input.use_seeker=tracking;input.range_valid=seeker.range_valid!=0;input.distance=seeker.range;input.radial_speed=seeker.range_rate;input.channel_first=c.common.counters[0];input.channel_last=c.common.counters[1];input.source_mask=p.designation_mask;input.time=body.time;input.dt=dt;input.lag_limit=c.lag_limit;
                if(services.navigation){if(services.navigation(services.context,nav_properties,navigation,view,input,c.noise,angles,rate))return 2;}
                else if(!ir_inertial_update(nav_properties,navigation,view,input,c.noise,angles,rate))return 2;
            }
        }
        bool use_projection=radar_phase_after_observation(parent,tracking,body.time,p.scan_half_sector,radar_property_float(p.mode_image[0],0x60),radar_property_float(p.mode_image[0],0x78),phase);
        float closing[3],range_squared=0.f,time_to_go=0.f;
        if(!tracking && !use_projection){__builtin_memcpy(closing,body.velocity,12);}
        else{
            float range=seeker.range,closure=seeker.closure;
            if(use_projection && (designation.present&1) && designation.range_valid){range=designation.range;closure=designation.closure;
                if(parent.use_target_velocity==1){float values[12]{};__builtin_memcpy(values+3,designation.direction,12);radar_return_world_direction(body.quaternion,values);radar_parent_closing_velocity(values+3,range,closure,rate,closing);}else __builtin_memcpy(closing,body.velocity,12);
            }else if(parent.use_target_velocity==1 && seeker.range_valid && seeker.closure_valid)radar_parent_closing_velocity(seeker.shared.direction,range,closure,rate,closing);
            else __builtin_memcpy(closing,body.velocity,12);
            range_squared=range*range;if(magnitude(closure)>4.e-19f)time_to_go=range/closure;
        }
        if(!services.orientation)return 2;IrOrientationRequest orientation{};orientation.elapsed=age;orientation.range_squared=range_squared;__builtin_memcpy(orientation.quaternion,body.quaternion,16);__builtin_memcpy(orientation.omega,c.common.body+10,12);__builtin_memcpy(orientation.angles,angles,8);orientation.context_value=c.common.auxiliary_value;orientation.dt=dt;
        float fins[2],aux[2],factors[4];__builtin_memcpy(fins,s+0x58,8);__builtin_memcpy(aux,s+0x60,8);__builtin_memcpy(factors,s+0x68,16);bool override=false;services.orientation(services.context,orientation,fins,aux,override);__builtin_memcpy(s+0x58,fins,8);__builtin_memcpy(s+0x60,aux,8);
        if(!override){
            if(!tracking && (phase.phase&0xfffffffbu)!=0)__builtin_memset(s+0x58,0,8);
            else{
                if(!services.guidance || !services.propulsion)return 2;IrGuidanceRequest guidance{};guidance.elapsed=age;guidance.time_to_hit=time_to_go;guidance.range_squared=range_squared;__builtin_memcpy(guidance.position,body.position,12);__builtin_memcpy(guidance.quaternion,body.quaternion,16);__builtin_memcpy(guidance.velocity,body.velocity,12);float inverse=magnitude(dt)>4.e-19f?1.f/dt:0.f;
                for(unsigned j=0;j<3;++j)guidance.feedback[j]=(body.velocity[j]-previous.velocity[j])*inverse;
                __builtin_memcpy(guidance.direction,seeker.shared.direction,12);__builtin_memcpy(guidance.angular_rate,rate,12);__builtin_memcpy(guidance.navigation,closing,12);guidance.dt=dt;guidance.context=&c.common;services.guidance(services.context,guidance,fins);__builtin_memcpy(s+0x58,fins,8);
                IrPropulsionRequest propulsion{};propulsion.elapsed=age;__builtin_memcpy(propulsion.position,body.position,12);__builtin_memcpy(propulsion.velocity,body.velocity,12);propulsion.time_to_hit=time_to_go;propulsion.closure=seeker.shared.direction[2]*closing[2]+(seeker.shared.direction[1]*closing[1]+seeker.shared.direction[0]*closing[0]);propulsion.dt=dt;services.propulsion(services.context,propulsion,factors);__builtin_memcpy(s+0x68,factors,16);
            }
        }
        image_float_set(s,0x50,observed.strength);
    }
    __builtin_memcpy(s+0xe0,&seeker,88);__builtin_memcpy(s+0x148,&navigation,44);image_word_set(s,0xd4,phase.phase);image_float_set(s,0xd8,phase.change_time);
    s[0x4c]=phase.phase>1 && phase.phase<0x80000000u;s[0x4d]=tracking;__builtin_memcpy(s+0x2c,seeker.shared.direction,12);
    float range_to_show=((c.group_collector^1)&unsigned(tracking))?seeker.target_value:seeker.range;image_float_set(s,0x38,range_to_show);
    image_float_set(s,0x20,(radar_property_float(p.mode_image[seeker.channel],0x78)+radar_property_float(p.mode_image[seeker.channel],0x60))*.5f);
    if(nav_properties.datalink==1){int index=ir_world_select_source(nav_properties.reconnect,nav_properties.channels_max,nav_properties.keep_last,navigation.source_tag,c.common.designations,c.common.designation_count,c.common.counters[0],c.common.counters[1],p.designation_mask);s[0x54]=index>=0?8:0;}
    state=work;return 0;
}
}
