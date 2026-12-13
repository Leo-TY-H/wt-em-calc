#pragma once
//Include after the existing engine typed guidance/physics declarations.
#include "engine_control_bridge.h"
#include "radar_manager_parent.h"
#include "radar_manager_runtime.h"
namespace wt_sensor {
struct RadarEngineRuntime {
    const unsigned char* flight_properties=nullptr;
    RadarSeekerRuntime seeker;
    //Only provider/source pose and optional original INS child overrides are
    //taken from this binding. Seeker and engine controllers are concrete below.
    RadarManagerServices producers{};
    EngineControlBridge* engine=nullptr;
};
inline bool radar_engine_provider_ready(void* pointer){auto& r=*static_cast<RadarEngineRuntime*>(pointer);return r.producers.provider_ready(r.producers.context);}
inline unsigned radar_engine_source_frame(void* pointer,const unsigned char* props,const unsigned char* navigation,float time,RadarIllumination& out){auto& r=*static_cast<RadarEngineRuntime*>(pointer);return r.producers.source_frame(r.producers.context,props,navigation,time,out);}
inline unsigned radar_engine_provider_pose(void* pointer,RadarProviderPose& out){auto& r=*static_cast<RadarEngineRuntime*>(pointer);return r.producers.provider_pose(r.producers.context,out);}
inline unsigned radar_engine_provider_velocity(void* pointer,double* out){auto& r=*static_cast<RadarEngineRuntime*>(pointer);return r.producers.provider_velocity(r.producers.context,out);}
inline unsigned radar_engine_projection(void* pointer,const IrInertialState& state,const float* receiver_origin,const float* receiver_velocity,const float* reference_origin,const float* reference_velocity,float limit,IrInertialProjection& out){auto& r=*static_cast<RadarEngineRuntime*>(pointer);return r.producers.project(r.producers.context,state,receiver_origin,receiver_velocity,reference_origin,reference_velocity,limit,out);}
inline unsigned radar_engine_navigation(void* pointer,const IrInertialProperties& props,IrInertialState& state,const IrInertialView& view,const IrInertialUpdate& update,const IrWorldNoiseTables* noise,float* angles,float* rate){auto& r=*static_cast<RadarEngineRuntime*>(pointer);return r.producers.navigation(r.producers.context,props,state,view,update,noise,angles,rate);}
inline unsigned radar_engine_seeker(void* pointer,const unsigned char* props,RadarTrackingState& state,const RadarBodyFrame& previous,const RadarBodyFrame& body,unsigned mode,const RadarDesignation& designation,const RadarIllumination& source,int part,float age,bool suppress,float epoch,RadarModeOutput& output){auto& r=*static_cast<RadarEngineRuntime*>(pointer);return radar_parent_runtime_seeker(r.seeker,props,state,previous,body,mode,designation,source,part,age,suppress,epoch,output);}
inline void radar_engine_orientation(void* pointer,const IrOrientationRequest& q,float* fins,float* auxiliary,bool& override){auto& r=*static_cast<RadarEngineRuntime*>(pointer);engine_control_orientation(r.engine,q,fins,auxiliary,override);}
inline void radar_engine_guidance(void* pointer,const IrGuidanceRequest& q,float* fins){auto& r=*static_cast<RadarEngineRuntime*>(pointer);engine_control_guidance(r.engine,q,fins);}
inline void radar_engine_propulsion(void* pointer,const IrPropulsionRequest& q,float* factors){auto& r=*static_cast<RadarEngineRuntime*>(pointer);engine_control_propulsion(r.engine,q,factors);}
inline RadarManagerServices radar_engine_services(RadarEngineRuntime& r){
    return {&r,r.producers.provider_ready?radar_engine_provider_ready:nullptr,
        r.producers.source_frame?radar_engine_source_frame:nullptr,r.producers.provider_pose?radar_engine_provider_pose:nullptr,
        r.producers.provider_velocity?radar_engine_provider_velocity:nullptr,
        r.producers.project?radar_engine_projection:nullptr,r.producers.navigation?radar_engine_navigation:nullptr,
        radar_engine_seeker,radar_engine_orientation,radar_engine_guidance,radar_engine_propulsion};
}
inline unsigned engine_radar_update(RadarEngineRuntime& runtime,RadarManagerState& manager,RadarManagerContext context,
        EngineControlBridge& bridge,const typed::Packet& previous,const typed::Packet& current,
        float elapsed,float surface_depth,float* controls){
    if(!controls || !runtime.flight_properties || !bridge.ready())return 2;
    for(unsigned j=0;j<14;++j){context.common.old_body[j]=float(previous[j]);context.common.body[j]=float(current[j]);}
    context.common.auxiliary_value=surface_depth;runtime.engine=&bridge;bridge.dependency=false;
    struct Rollback {typed::Controllers& target;typed::Controllers saved;bool accepted=false;
        ~Rollback(){if(!accepted)target=saved;}} rollback{*bridge.controllers,*bridge.controllers};
    RadarManagerState next=manager;auto services=radar_engine_services(runtime);
    unsigned status=radar_manager_update(runtime.flight_properties,next,context,elapsed,services);
    if(status || bridge.dependency)return 2;
    __builtin_memcpy(controls,next.bytes+0x58,32);manager=next;rollback.accepted=true;return 0;
}
}
