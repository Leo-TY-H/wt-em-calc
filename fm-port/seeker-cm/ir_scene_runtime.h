#pragma once
#include "ir_scene.h"
#include "ir_manager.h"
#include "ir_manager_provider.h"
#include "ir_manager_prelaunch.h"
#include "ir_manager_launch.h"
#include "ir_manager_factory.h"
#include "ir_manager_commands.h"
namespace wt_sensor {
// Connects the recovered modes and parents to the real scene service. Engine
// orientation/guidance/propulsion remain the existing workstream's callbacks.
struct IrSeekerRuntime {
    const unsigned char* flight_properties=nullptr;
    const unsigned char* optical_properties=nullptr;
    IrSceneSettings scene_settings{};OpticalModeSettings mode_settings{};
    IrSceneBindings world{};IrManagerProviderBindings provider{};
    IrManagerServices engine{};
    unsigned dependency=0;const unsigned char* active_optical=nullptr;
};
inline bool ir_runtime_observation(void* pointer,unsigned char* state,const float* body,float dt,
        bool collect,bool query,bool surface,signed char& part,ObservationOutput& output){
    auto& r=*static_cast<IrSeekerRuntime*>(pointer);if(r.dependency)return false;
    unsigned result=ir_scene_observe(r.active_optical,state,body,dt,collect,query,surface,part,output,r.scene_settings,r.world);
    if(result>1){r.dependency=2;return false;}return result==1;
}
inline unsigned ir_runtime_mode(IrSeekerRuntime& r,const unsigned char* properties,unsigned char* state,
        const float* old_body,const float* body,unsigned mode,const OpticalDesignation& designation,bool query,
        bool suppress,float transition_time,signed char& part,OpticalModeOutput& output,unsigned additional_mask=0){
    (void)transition_time; //Only the separately guarded spiral branch uses it.
    if(!properties || !state || !old_body || !body || !r.world.status)return 2;
    if(r.world.status(r.world.context))return 2;
    unsigned char image[104];__builtin_memcpy(image,state,104);signed char selected=part;OpticalModeOutput out=output;
    r.dependency=0;r.active_optical=properties;OpticalModeServices services{&r,ir_runtime_observation};
    unsigned result=optical_mode_update(properties,image,old_body,body,mode,designation,additional_mask,query,suppress,selected,r.mode_settings,out,services);
    r.active_optical=nullptr;
    if(result || r.dependency || r.world.status(r.world.context)){r.dependency=2;return 2;}
    __builtin_memcpy(state,image,104);part=selected;output=out;return 0;
}
inline unsigned ir_runtime_parent_seeker(void* pointer,unsigned char* state,const float* old_body,const float* body,
        unsigned mode,const OpticalDesignation& designation,bool query,bool suppress,float transition,
        signed char& part,OpticalModeOutput& out){
    auto& r=*static_cast<IrSeekerRuntime*>(pointer);
    return ir_runtime_mode(r,r.optical_properties,state,old_body,body,mode,designation,query,suppress,transition,part,out,0);
}
inline unsigned ir_runtime_prelaunch_seeker(void* pointer,const unsigned char* properties,unsigned char* state,
        const float* old_body,const float* body,unsigned mode,const OpticalDesignation& designation,bool query,
        bool suppress,float transition,signed char& part,OpticalModeOutput& out,unsigned additional){
    return ir_runtime_mode(*static_cast<IrSeekerRuntime*>(pointer),properties,state,old_body,body,mode,designation,query,suppress,transition,part,out,additional);
}
inline bool ir_runtime_provider_ready(void* pointer){auto& r=*static_cast<IrSeekerRuntime*>(pointer);return r.engine.provider_ready(r.engine.context);}
inline unsigned ir_runtime_projection(void*,const float* body,const unsigned char* state,float rate_limit,IrInertialDirection& out){return ir_manager_project(body,state,rate_limit,out);}
inline unsigned ir_runtime_provider_update(void* pointer,unsigned char* state,const unsigned char* properties,
        const IrManagerContext& context,bool tracking,float dt,float* angles,float* rate){
    auto& r=*static_cast<IrSeekerRuntime*>(pointer);return ir_manager_provider_update(state,properties,context,tracking,dt,angles,rate,r.provider);
}
inline void ir_runtime_orientation(void* pointer,const IrOrientationRequest& request,float* fins,float* auxiliary,bool& override){auto& r=*static_cast<IrSeekerRuntime*>(pointer);r.engine.orientation(r.engine.context,request,fins,auxiliary,override);}
inline void ir_runtime_guidance(void* pointer,const IrGuidanceRequest& request,float* fins){auto& r=*static_cast<IrSeekerRuntime*>(pointer);r.engine.guidance(r.engine.context,request,fins);}
inline void ir_runtime_propulsion(void* pointer,const IrPropulsionRequest& request,float* factors){auto& r=*static_cast<IrSeekerRuntime*>(pointer);r.engine.propulsion(r.engine.context,request,factors);}
inline IrManagerServices ir_runtime_manager_services(IrSeekerRuntime& r){
    return {&r,r.engine.provider_ready?ir_runtime_provider_ready:nullptr,ir_runtime_projection,ir_runtime_provider_update,
        ir_runtime_parent_seeker,r.engine.orientation?ir_runtime_orientation:nullptr,r.engine.guidance?ir_runtime_guidance:nullptr,r.engine.propulsion?ir_runtime_propulsion:nullptr};
}
inline unsigned ir_runtime_update(IrSeekerRuntime& runtime,IrManagerState& state,const IrManagerContext& context,float elapsed){
    auto services=ir_runtime_manager_services(runtime);return ir_manager_update(runtime.flight_properties,runtime.optical_properties,state,context,elapsed,services);
}
inline IrPrelaunchServices ir_runtime_prelaunch_services(IrSeekerRuntime& runtime,
        const IrWorldAimServices& aim,const IrWorldSourceServices& world){
    return {&runtime,runtime.engine.provider_ready?ir_runtime_provider_ready:nullptr,aim,world,ir_runtime_prelaunch_seeker};
}
}
