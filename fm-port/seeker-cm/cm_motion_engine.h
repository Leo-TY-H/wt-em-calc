#pragma once
#include "cm_motion.h"
#include "../../scripts/missile_native/body.h"
namespace wt_sensor {
// Bridge to the existing missile engine, without changing its owned sources.
// It intentionally binds below body_advance: propulsion has already run in
// the caller1414133b0 and must not run again during the common body substeps.
struct CmEngineAirDomain {
    bool loaded_properties_ready;
    bool zero_wind,zero_extra_cx_and_lever,zero_mass_term,zero_angular_environment;
    bool gravity_and_cxi_enabled;
};
enum class CmEngineChildStatus {ok,missing_properties,environment_dependency,water_dependency};
inline wtm_body cm_engine_body(const CmBody& b){
    wtm_body out{};
    out.position=V3(b.position[0],b.position[1],b.position[2]);
    out.quaternion={b.quaternion[0],b.quaternion[1],b.quaternion[2],b.quaternion[3]};
    out.velocity=V3(b.velocity[0],b.velocity[1],b.velocity[2]);out.omega=V3(b.omega[0],b.omega[1],b.omega[2]);
    out.time=b.time;out.seed=b.seed;out.body_random=b.body_random;
    for(unsigned j=0;j<4;++j)out.clocks[j]=b.clocks[j];
    out.water=b.water;out.distance=b.distance;out.water_distance=b.water_distance;
    out.surface_depth=b.surface_depth;out.immersion=b.immersion;return out;
}
inline void cm_engine_store_body(const wtm_body& in,CmBody& b){
    b.position[0]=in.position.x;b.position[1]=in.position.y;b.position[2]=in.position.z;
    b.quaternion[0]=in.quaternion.x;b.quaternion[1]=in.quaternion.y;b.quaternion[2]=in.quaternion.z;b.quaternion[3]=in.quaternion.w;
    b.velocity[0]=in.velocity.x;b.velocity[1]=in.velocity.y;b.velocity[2]=in.velocity.z;
    b.omega[0]=in.omega.x;b.omega[1]=in.omega.y;b.omega[2]=in.omega.z;
    b.time=in.time;b.seed=in.seed;b.body_random=in.body_random;
    for(unsigned j=0;j<4;++j)b.clocks[j]=in.clocks[j];
    b.water=static_cast<unsigned char>(in.water);b.distance=in.distance;b.water_distance=in.water_distance;
    b.surface_depth=in.surface_depth;b.immersion=in.immersion;
    // density_slot, translation, native padding and tail have no counterpart
    // in the established engine ABI and therefore retain their carried values.
}
// The existing aero_forces/integrate_body child domain is explicit. This is
// not a replacement for complete1414251a0 (environment sampling, correction,
// cloud/lifetime/history and collision branches remain in its caller).
// A rejected child leaves the state untouched and must propagate dependency.
inline CmEngineChildStatus cm_engine_air_substep(CmBody& body,const wtm_body_props* properties,
        const CmPropulsionState& propulsion,const CmEngineAirDomain& domain,
        float dt,float absolute_time,wtm_forces* observed=nullptr){
    if(!domain.loaded_properties_ready || !properties)return CmEngineChildStatus::missing_properties;
    if(!(domain.zero_wind && domain.zero_extra_cx_and_lever && domain.zero_mass_term &&
         domain.zero_angular_environment && domain.gravity_and_cxi_enabled))return CmEngineChildStatus::environment_dependency;
    if(body.water || body.immersion!=0.f)return CmEngineChildStatus::water_dependency;
    wtm_body carried=cm_engine_body(body);wtm_forces forces;
    aero_forces(properties,carried.position.y,carried.velocity,carried.quaternion,carried.omega,
                propulsion.fins3b4[0],propulsion.fins3b4[1],dt,
                V3(propulsion.force60c[0],propulsion.force60c[1],propulsion.force60c[2]),
                V3(propulsion.torque618[0],propulsion.torque618[1],propulsion.torque618[2]),
                propulsion.mass_lost62c,0.f,carried.body_random,&forces);
    integrate_body(&carried,forces.acceleration,forces.angular_acceleration,dt,absolute_time,propulsion.clock_rates630);
    cm_engine_store_body(carried,body);if(observed)*observed=forces;return CmEngineChildStatus::ok;
}
}
