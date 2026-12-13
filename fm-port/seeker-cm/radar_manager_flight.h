#pragma once
#include "radar_manager.h"
#include "radar_manager_phase.h"
#include "radar_support_illumination.h"
#include "radar_observation_return.h"
namespace wt_sensor {
struct RadarFlightSeekerState {RadarTrackingState seeker;RadarParentPhase phase;IrInertialState navigation;};
struct RadarFlightSeekerInput {RadarBodyFrame previous,current;float age,lag_limit;int first_channel,last_channel;bool enabled,suppress;};
struct RadarFlightSeekerOutput {
    RadarModeOutput sensor;float closing_velocity[3],range_squared,time_to_go;
    bool active,tracking,allow_guidance;int datalink_index;
};
// Scalar inverse rotation duplicated by145524c20 around14552554x. Keep this
// association distinct from the shared INS helper's Y=(Z+Y)+X expression.
inline void radar_parent_body(const float* q,const float* v,float* out){
    float x=q[0],y=q[1],z=q[2],w=q[3],negative=-2.f*w,xz=x*(z+z),yz=(z+z)*y,xy=(x+x)*y,ww=(w*w+w*w)+(-1.f);
    out[0]=((y*negative+xz)*v[2]+(xy-negative*z)*v[1])+((x*x+x*x)+ww)*v[0];
    out[1]=((yz-x*negative)*v[2]+(xy+negative*z)*v[0])+((y*y+y*y)+ww)*v[1];
    out[2]=(((z*z+z*z)+ww)*v[2]+(x*negative+yz)*v[1])+(xz-y*negative)*v[0];
}
inline void radar_parent_closing_velocity(const float* direction,float range,float closure,const float* rate,float* output){
    float x=direction[0]*range,y=direction[1]*range,z=direction[2]*range;
    output[2]=direction[2]*closure+(rate[0]*y-x*rate[1]);
    output[1]=direction[1]*closure+(x*rate[2]-z*rate[0]);
    output[0]=direction[0]*closure+(z*rate[1]-y*rate[2]);
}
// Seeker/navigation stage within145524c20. The existing engine owns the later
// orientation14550c180, guidance14550e570 and motor14550f630 calls; this output
// supplies their actual range/velocity/LOS inputs without replacing physics.
// Services::provider returns actual launcher presence and its current record
// view; Services::illumination executes1455218d0 for SARH. Services::mode binds
// the chosen source and invokes radar_mode_update/real observation services.
template<class Services> inline bool radar_flight_seeker(const RadarParentProperties& parent,const RadarSeekerProperties& properties,
        const IrInertialProperties& navigation_properties,const IrWorldNoiseTables* noise,const RadarFlightSeekerInput& input,
        RadarFlightSeekerState& state,RadarFlightSeekerOutput& output,Services& services){
    RadarFlightSeekerState next=state;RadarFlightSeekerOutput out=output;out.tracking=false;out.sensor.tracking=false;out.sensor.reported.count=0;out.sensor.strength=0.f;out.range_squared=0.f;out.time_to_go=0.f;out.allow_guidance=false;out.datalink_index=-1;
    if(!properties.mode_count || next.seeker.channel>=properties.mode_count)return false;
    const auto& body=input.current;float dt=body.time-input.previous.time;RadarDesignation designation{};
    if(input.enabled){
        radar_phase_before_observation(parent,properties.channels[0].tracking.shared.cosine_square,next.navigation,body.position,next.seeker.shared.direction,input.age,input.previous.time,body.time,next.phase);
        IrInertialView provider{};bool provider_present=false;if(!services.provider(provider,provider_present))return false;if(provider.count && !provider.records)return false;
        RadarIllumination illumination{};
        if(!properties.semi_active)illumination=radar_own_illumination(body,next.seeker);
        else if(!services.illumination(parent,properties,navigation_properties,next.navigation,provider,body.time,illumination))return false;
        bool use_navigation=provider_present && parent.inertial_navigation==1 && next.navigation.valid==1;
        if(use_navigation && next.phase.phase!=3){
            float origin[3];__builtin_memcpy(origin,provider.origin,12);
            if(navigation_properties.datalink==1){int index=ir_world_select_source(navigation_properties.reconnect,navigation_properties.channels_max,navigation_properties.keep_last,next.navigation.source_tag,provider,input.first_channel,input.last_channel,properties.designation_mask);
                if(index>=0 && provider.records[index].bytes[2]==1)__builtin_memcpy(origin,provider.records[index].bytes+4,12);
            }
            const float* reference_origin=properties.semi_active?origin:body.position;const float* reference_velocity=properties.semi_active?provider.velocity:body.velocity;
            auto projection=ir_inertial_project(next.navigation,body.position,body.velocity,reference_origin,reference_velocity,2147440000.f); //1472a92b4
            designation.present=projection.valid;radar_parent_body(body.quaternion,projection.direction,designation.direction);radar_parent_body(body.quaternion,projection.rate,designation.angular_rate);
            designation.range_valid=1;designation.range=projection.distance;designation.closure_valid=1;designation.closure=projection.closure;designation.target_id=next.seeker.associated_id;
        }
        if(!services.mode(properties,next.seeker,input.previous,body,radar_phase_mode(next.phase.phase),designation,illumination,input.suppress,input.age,next.phase.change_time,out.sensor))return false;
        out.tracking=out.sensor.tracking;
        if(use_navigation){
            const auto& distance=properties.channels[next.seeker.channel].tracking.distance;
            bool update=!out.tracking || (next.seeker.gap<=.0010000000474974513f && (distance.present!=1 || !next.seeker.range_valid || distance.minimum*1.100000023841858f<=next.seeker.range));
            if(update){
                IrInertialUpdate nav{};__builtin_memcpy(nav.origin,body.position,12);__builtin_memcpy(nav.quaternion,body.quaternion,16);__builtin_memcpy(nav.velocity,body.velocity,12);__builtin_memcpy(nav.direction,next.seeker.shared.direction,12);__builtin_memcpy(nav.angular_rate,next.seeker.shared.rate,12);
                nav.use_seeker=out.tracking;nav.range_valid=next.seeker.range_valid!=0;nav.distance=next.seeker.range;nav.radial_speed=next.seeker.range_rate;nav.channel_first=input.first_channel;nav.channel_last=input.last_channel;nav.source_mask=properties.designation_mask;nav.time=body.time;nav.dt=dt;nav.lag_limit=input.lag_limit;
                if(!ir_inertial_update(navigation_properties,next.navigation,provider,nav,noise,out.sensor.head.angles,out.sensor.head.angular_rate))return false;
            }
        }
        bool projected=radar_phase_after_observation(parent,out.tracking,body.time,properties.scan_half_sector,radar_property_float(properties.mode_image[0],0x60),radar_property_float(properties.mode_image[0],0x78),next.phase);
        float range=0.f,closure=0.f;
        if(projected && (designation.present&1) && designation.range_valid){
            range=designation.range;closure=designation.closure;
            if(parent.use_target_velocity==1){float values[12]{};__builtin_memcpy(values+3,designation.direction,12);radar_return_world_direction(body.quaternion,values);radar_parent_closing_velocity(values+3,range,closure,out.sensor.head.angular_rate,out.closing_velocity);}
            else __builtin_memcpy(out.closing_velocity,body.velocity,12);
            out.allow_guidance=true;
        }else if(out.tracking || next.phase.phase==0 || next.phase.phase==4){
            range=next.seeker.range;closure=next.seeker.closure;
            if(parent.use_target_velocity==1 && next.seeker.range_valid && next.seeker.closure_valid)radar_parent_closing_velocity(next.seeker.shared.direction,range,closure,out.sensor.head.angular_rate,out.closing_velocity);
            else __builtin_memcpy(out.closing_velocity,body.velocity,12);out.allow_guidance=true;
        }else __builtin_memcpy(out.closing_velocity,body.velocity,12);
        out.range_squared=range*range;out.time_to_go=magnitude(closure)>4.e-19f?range/closure:0.f;
        if(navigation_properties.datalink==1)out.datalink_index=ir_world_select_source(navigation_properties.reconnect,navigation_properties.channels_max,navigation_properties.keep_last,next.navigation.source_tag,provider,input.first_channel,input.last_channel,properties.designation_mask);
    }
    out.active=next.phase.phase>1 && next.phase.phase<0x80000000u;state=next;output=out;return true;
}
}
