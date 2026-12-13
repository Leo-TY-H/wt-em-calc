#pragma once
namespace wt_sensor {
struct ProjectileLifetime {
    float birth_time,lifetime,distance_limit,origin[3];
    unsigned char expired;
};
// Current Rocket frame gate 141413cc2..141413d79. This is not deletion:
// the caller 140308756..14030876c treats a false frame return with expired=1
// differently from another false return. Preserve the sticky byte and let the
// native scene lifecycle decide disposal and source-enumeration membership.
inline bool projectile_lifetime_gate(ProjectileLifetime& state,const float* position,float now){
    float deadline=state.lifetime+state.birth_time;
    // UCOMISS/JAE: an unordered deadline also reaches the expiration arm.
    bool expired=!(deadline>=now);
    if(!expired && !(0.f>=state.distance_limit)){
        float z=state.origin[2]-position[2],x=state.origin[0]-position[0],y=state.origin[1]-position[1];
        float square=(z*z+y*y)+x*x;
        expired=square>=state.distance_limit*state.distance_limit;
    }
    if(expired)state.expired=1;
    return !expired;
}
}
