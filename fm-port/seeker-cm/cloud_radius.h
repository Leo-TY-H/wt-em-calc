#pragma once
#include "response_math.h"
namespace wt_sensor {
struct CloudRadiusSettings {
    float from_speed,from_viscosity,speed_from_viscosity,maximum_radius,radius_multiplier;
    float altitude_limit,density_scale;
};
// 1414273b6..141427521 inside 1414251a0. The caller supplies the current
// projectile altitude/velocity and the original caller's elapsed interval.
// This is the cloud-radius update only, not movement, age, expiry or admission.
inline float cloud_radius_step(unsigned char is_cloud,float old_radius,float altitude,
                               const float* velocity,float dt,const CloudRadiusSettings& s,bool fused){
    if(is_cloud!=1)return old_radius;
    float speed=__builtin_sqrtf(velocity[2]*velocity[2]+(velocity[1]*velocity[1]+velocity[0]*velocity[0]));
    float h=smin(altitude,s.altitude_limit),polynomial=2.287190065873038e-19f*h-5.83556030646186e-14f;
    polynomial=polynomial*h+3.5311800150594763e-9f;polynomial=polynomial*h-9.593870345270261e-5f;polynomial=polynomial*h+1.f;
    float density=((s.altitude_limit*s.density_scale)*polynomial)/smax(altitude,s.altitude_limit);
    float speed_gain=1.f-response_exp((-speed)*s.from_speed,fused);
    float density_gain=1.f-response_exp((-s.from_viscosity)/density,fused);
    if(!(magnitude(density)>4.e-19f))density_gain=0.f;
    // Current native order differs from the historical .75 source port.
    float target=((s.radius_multiplier*s.maximum_radius)*speed_gain)*density_gain;
    target=smax(target,old_radius);float tau=density*s.speed_from_viscosity;
    if(tau>=1.e-9f)target=(target-old_radius)*(1.f-response_exp((-dt)/tau,fused))+old_radius;
    return target;
}
}
