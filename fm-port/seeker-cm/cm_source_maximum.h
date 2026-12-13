#pragma once
#include "cm_source.h"
#include "projectile_max_signature.h"
namespace wt_sensor {
//Rocket source+8 ->141415840 ->143882d70 ->143881f70. Separate from
//query-time source+10: maximum has no current-age envelope or guidance merge.
inline bool cm_source_maximum(CmSourceContext& source,unsigned family,unsigned mask,float scale,float& output){
    if(source.dependency!=CmSourceDependency::none)return false;
    if(!(0x1au>>(family&31)&1)){output=0.f;return true;}
    if(!source.current244 || !source.globals || !source.signature_properties){source.dependency=CmSourceDependency::signature;return false;}
    if(family==1 && !source.radar_cache_ready && ((signature_word(source.signature_properties+0x334)|source.globals->common.radar_mask)&mask)){
        source.dependency=CmSourceDependency::radar_cache;return false;
    }
    const auto& globals=*source.globals;Query q=globals.common;q.family=family;q.mask=mask;q.source_scale=scale;
    q.radius=source.runtime.cloud_radius;q.include_own=(source.runtime.flag14b&source.runtime.property8e)^1;
    q.geometry[0]=source.caliber150;q.geometry[1]=source.length180;__builtin_memcpy(q.velocity,source.current244->velocity,12);
    ThermalSettings thermal=globals.thermal;thermal.height=source.current244->position[1];float result;
    auto status=rocket_max_signature(source.signature_properties,q,source.motors,source.motor_count,globals.engine_mask,globals.engine_multiplier,
        globals.thermal_ready?&thermal:nullptr,globals.thermal_rows,globals.thermal_count,globals.fused,result);
    if(status!=ok){source.dependency=status==thermal_dependency?CmSourceDependency::thermal:CmSourceDependency::signature;return false;}
    output=result;return true;
}
}
