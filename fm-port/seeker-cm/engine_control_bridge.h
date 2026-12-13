#pragma once
// Include after the existing engine's typed/typed_guidance.h. The engine owns
// these already reconstructed controller functions and their property/state
// layouts. This adapter converts their transport types without replacing them.
#include "ir_scene_runtime.h"
namespace wt_sensor {
struct EngineControlBridge {
    const typed::ControlProps* properties=nullptr;
    typed::Controllers* controllers=nullptr;
    const float* motor_clocks=nullptr;
    bool matrix_velocity_frame=false;
    void* provider_context=nullptr;
    bool (*provider_available)(void*)=nullptr;
    bool dependency=false;
    bool ready()const{return properties && controllers && motor_clocks;}
};
template<unsigned N> inline std::array<double,N> engine_control_vector(const float* values){
    std::array<double,N> result;for(unsigned j=0;j<N;++j)result[j]=double(values[j]);return result;
}
inline bool engine_control_provider_ready(void* pointer){
    auto& bridge=*static_cast<EngineControlBridge*>(pointer);
    if(!bridge.provider_available){bridge.dependency=true;return false;}
    return bridge.provider_available(bridge.provider_context);
}
inline void engine_control_orientation(void* pointer,const IrOrientationRequest& q,float* fins,float* auxiliary,bool& override){
    auto& bridge=*static_cast<EngineControlBridge*>(pointer);if(!bridge.ready()){bridge.dependency=true;return;}
    auto result=typed::orientation_service(*bridge.properties,bridge.controllers->orientation,
        double(q.elapsed),double(q.range_squared),engine_control_vector<4>(q.quaternion),engine_control_vector<3>(q.omega),
        engine_control_vector<2>(q.angles),double(q.context_value),double(q.dt));
    for(unsigned j=0;j<2;++j){fins[j]=float(result.fins[j]);auxiliary[j]=float(result.auxiliary[j]);}override=result.override_;
}
inline void engine_control_guidance(void* pointer,const IrGuidanceRequest& q,float* fins){
    auto& bridge=*static_cast<EngineControlBridge*>(pointer);if(!bridge.ready()){bridge.dependency=true;return;}
    auto result=typed::guidance_service(*bridge.properties,bridge.controllers->guidance,bridge.motor_clocks,
        double(q.elapsed),double(q.time_to_hit),double(q.range_squared),engine_control_vector<3>(q.position),
        engine_control_vector<4>(q.quaternion),engine_control_vector<3>(q.velocity),engine_control_vector<3>(q.feedback),
        engine_control_vector<3>(q.direction),engine_control_vector<3>(q.angular_rate),engine_control_vector<3>(q.navigation),
        double(q.dt),engine_control_vector<2>(fins),bridge.matrix_velocity_frame);
    for(unsigned j=0;j<2;++j)fins[j]=float(result[j]);
}
inline void engine_control_propulsion(void* pointer,const IrPropulsionRequest& q,float* factors){
    auto& bridge=*static_cast<EngineControlBridge*>(pointer);if(!bridge.ready()){bridge.dependency=true;return;}
    auto result=typed::propulsion_service(*bridge.properties,bridge.controllers->propulsion,double(q.elapsed),
        engine_control_vector<3>(q.position),engine_control_vector<3>(q.velocity),double(q.time_to_hit),double(q.closure),double(q.dt));
    for(unsigned j=0;j<4;++j)factors[j]=float(result[j]);
}
inline bool engine_bind_ir_controls(IrSeekerRuntime& runtime,EngineControlBridge& bridge){
    if(!bridge.ready())return false;
    runtime.engine.context=&bridge;
    runtime.engine.provider_ready=bridge.provider_available?engine_control_provider_ready:nullptr;
    runtime.engine.orientation=engine_control_orientation;runtime.engine.guidance=engine_control_guidance;
    runtime.engine.propulsion=engine_control_propulsion;return true;
}
// Invocation is after body integration and before the existing end-speed cap,
// at typed::flight_update's guidance call site. Old/new packets are copied as
// exact float32 inputs; the original native parents compute their own interval.
inline unsigned engine_ir_update(IrSeekerRuntime& runtime,IrManagerState& manager,IrManagerContext context,
        EngineControlBridge& bridge,const typed::Packet& previous,const typed::Packet& current,
        float elapsed,float surface_depth,float* controls){
    if(!controls || !engine_bind_ir_controls(runtime,bridge))return 2;
    for(unsigned j=0;j<14;++j){context.old_body[j]=float(previous[j]);context.body[j]=float(current[j]);}
    context.auxiliary_value=surface_depth;bridge.dependency=false;
    struct Rollback {typed::Controllers& target;typed::Controllers saved;bool accepted=false;
        ~Rollback(){if(!accepted)target=saved;}} rollback{*bridge.controllers,*bridge.controllers};
    auto state=manager;
    unsigned status=ir_runtime_update(runtime,state,context,elapsed);
    if(status || bridge.dependency)return 2;
    __builtin_memcpy(controls,state.bytes+0x58,32);manager=state;rollback.accepted=true;return 0;
}
}
