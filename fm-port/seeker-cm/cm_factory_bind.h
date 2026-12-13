#pragma once
#include "cm_factory_reset.h"
#include "cm_factory_setup.h"
namespace wt_sensor {
struct CmBoundRocketProperties {
    unsigned long long key;CmResetProperties reset;
    const unsigned* owner_events148;unsigned owner_event_count;
};
enum class CmBindStatus {ok,not_found,property_dependency,geometry_dependency,optional_profile_dependency};
//Current CM path of1414174a0..141417e2c. Registry lookup retains native null
//versus unavailable dependency. The property constructor14140e320 zeros+a28
//and+a30 and sets+9f0=-1; only `orientationEngineFX` child1478d0b0e populates
//that path. All24 current CM options lack it and `star`. Those guards are
//checked against the actual loaded packet, never guessed from projectile name.
template<class Services> inline CmBindStatus cm_bind_rocket_properties(unsigned char* body,
        unsigned property_id,const CmResetWorld& world,unsigned& shared_seed,Services& services){
    const CmBoundRocketProperties* properties=nullptr;
    if(!services.rocket_properties_147bac950(property_id,properties))return CmBindStatus::property_dependency;
    if(!properties)return CmBindStatus::not_found;
    const auto& loaded=properties->reset;const auto* p=loaded.bytes;
    if(!body || !p || loaded.size<0xa60)return CmBindStatus::property_dependency;
    if(!(cm_image_load<float>(p,0x9ac)<=0.f) ||
       (cm_image_load<int>(p,0x9f0)>=0 && cm_image_load<unsigned long long>(p,0xa28)!=cm_image_load<unsigned long long>(p,0xa30)))
        return CmBindStatus::optional_profile_dependency;
    cm_image_store(body,0x750,properties->key);body[0x788]=0;
    if(!cm_reset_rocket(body,&loaded,world,shared_seed,services))return CmBindStatus::property_dependency;
    CmSetupGeometry geometry{};
    if(!services.geometry_resource(cm_image_load<unsigned>(p,0xc),geometry) || !geometry.scalars ||
       (geometry.row_count && !geometry.rows))return CmBindStatus::geometry_dependency;
    if(geometry.scalars!=body+0x150){
        __builtin_memcpy(body+0x150,geometry.scalars,104);
        if(!services.copy_geometry_rows(body,geometry.rows,geometry.row_count))return CmBindStatus::geometry_dependency;
    }
    cm_image_store(body,0x384,0u);cm_image_store(body,0x75c,0u);body[0x758]=0;cm_image_store(body,0x77c,0u);
    body[0xb4]=0;body[0x748]=0;body[0x778]=1;cm_image_store(body,0x74c,0xffffffffu);
    auto helper=cm_image_load<unsigned long long>(body,0x760);
    if(helper)services.bind_effect_141ba90f0(helper,properties->key+0x8b8,cm_image_load<float>(p,0x110));
    cm_image_store(body,0x7a0,properties->key+0x948);
    __builtin_memset(body+0x7a8,0,16);cm_image_store(body,0x7b8,0xffffffff00000000ull);__builtin_memset(body+0x7c0,0,16);body[0x7c8]=1;
    if(cm_image_load<unsigned>(p,0x670) && cm_image_load<float>(p,0x678)>0.f)body[0x735]=0;
    return CmBindStatus::ok;
}
}
