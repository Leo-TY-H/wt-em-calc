#pragma once
#include "cm_factory_bind.h"
namespace wt_sensor {
struct CmFactoryAmmunition {unsigned base_id,override_id;};
struct CmFactoryGroup {const CmFactoryAmmunition*const* entries;unsigned count;};
struct CmFactoryGun {
    unsigned long long key,vtable_key,owner_key,mount380;
    unsigned fallback49c;const CmFactoryGroup* groups;unsigned group_count;
    float arm388,distance374;
};
struct CmFactoryOwner {
    unsigned long long key;unsigned flags94;float distance_b70,range_multiplier15a4;
    unsigned char fuze1c40;
};
struct CmFactoryWorld {
    unsigned reference_epoch,mode470;float geometry_gate2b34;
    bool tracking_manager_present,owner_event_manager_present;
    float camera147c9c100[3];
};
enum class CmFactoryStatus {ok,invalid_group,invalid_entry,null_entry,dependency,bind_failed,guidance_dependency};
struct CmFactoryResult {CmFactoryStatus status;unsigned char native_return;bool allocated;};
inline int cm_factory_birth_tick(float time){
    double scaled=double(time)*dvalue(0x4047fffff4000006ull); //1472ba0c8
    double bias=dvalue((dbits(scaled)&0x8000000000000000ull)|0x3fdfffffffffffffull); //1472b8910
    double value=scaled+bias;
    if(!(value>=-2147483648. && value<2147483648.))return (-2147483647-1);
    return int(value);
}
//Fresh current-CM factory141439a30..14143a358. The native selected token is
//high-nibble group/low-nibble ammunition, with override-ID fallback. The common
//launch record is0xf8 bytes; its fallback property ID is+f0. Reused/aliased
//native wrapper modes are outside this explicitly fresh allocation entry.
//The caller's marker is preserved unless the native owner checks set it to1.
template<class Services> inline CmFactoryResult cm_create_fresh_rocket(const unsigned char* record,
        const CmFactoryGun* gun,const CmFactoryOwner* owner,const CmFactoryWorld& world,
        const CmFreshRocketGlobals& globals,const CmResetWorld& reset_world,unsigned& shared_seed,
        CmFreshRocketImage& image,unsigned char& owner_marker,Services& services){
    if(!record)return {CmFactoryStatus::dependency,0,false};
    unsigned fallback=cm_image_load<unsigned>(record,0xf0),selected=fallback;
    if(gun){
        if(gun->vtable_key==0x146da8458ull){
            unsigned group=record[0x6c]>>4,entry=record[0x6c]&15;
            if(group>=gun->group_count){services.invalid_group_144103ae0(group,gun->group_count);return {CmFactoryStatus::invalid_group,1,false};}
            if(!gun->groups)return {CmFactoryStatus::dependency,0,false};
            const auto& g=gun->groups[group];
            if(entry>=g.count){services.invalid_entry_144103ae0(entry,g.count);return {CmFactoryStatus::invalid_entry,1,false};}
            if(!g.entries)return {CmFactoryStatus::dependency,0,false};
            const auto* ammunition=g.entries[entry];
            if(!ammunition){services.null_entry_144103ae0();return {CmFactoryStatus::null_entry,1,false};}
            selected=ammunition->override_id!=0xffffffffu?ammunition->override_id:ammunition->base_id;
        }else selected=gun->fallback49c;
        if(record[0xd8]==1){
            const CmBoundRocketProperties* replacement=nullptr;
            if(!services.rocket_properties_147bac950(selected,replacement))return {CmFactoryStatus::dependency,0,false};
            if(replacement){if(!replacement->reset.bytes || replacement->reset.size<0x944)return {CmFactoryStatus::dependency,0,false};selected=cm_image_load<unsigned>(replacement->reset.bytes,0x940);}
        }
    }
    //Descriptor lookup/allocation services retain native scene type identity;
    //the construction image itself performs all current default stores/draws.
    if(!services.allocate_fresh_141439a30(0x2c8f7a75u,0x808u,globals))return {CmFactoryStatus::dependency,0,false};
    cm_construct_fresh_rocket(globals,shared_seed,image);
    auto* body=image.body;unsigned binding=selected!=0xffffffffu?selected:fallback;
    CmBindStatus bound=cm_bind_rocket_properties(body,binding,reset_world,shared_seed,services);
    if(bound!=CmBindStatus::ok)return {bound==CmBindStatus::not_found?CmFactoryStatus::bind_failed:CmFactoryStatus::dependency,1,true};
    const CmBoundRocketProperties* properties=services.bound_properties(cm_image_load<unsigned long long>(body,0x750));
    if(!properties || !properties->reset.bytes || properties->reset.size<0xa60)return {CmFactoryStatus::dependency,0,true};
    const auto* p=properties->reset.bytes;
    if(cm_image_load<unsigned long long>(p,0x160))return {CmFactoryStatus::guidance_dependency,0,true};
    cm_image_store(body,0x340,cm_factory_birth_tick(cm_image_load<float>(record,0x4c)));
    float arm=gun && !(gun->arm388<=0.f)?gun->arm388:cm_image_load<float>(p,0x10c);cm_image_store(body,0x378,arm);body[0x344]=record[0x6c];
    body[0x778]=gun && !gun->mount380 && record[0xd8]==0 && world.mode470!=8 && (world.mode470&~1u)!=6;
    CmSetupGeometry geometry{};
    if(!services.geometry_resource(selected,geometry) || !geometry.scalars)return {CmFactoryStatus::dependency,0,true};
    if(world.geometry_gate2b34<=cm_image_load<float>(geometry.scalars,0) && world.tracking_manager_present)services.tracking_add_141bd2a40(body,0);
    if(owner){
        if(properties->owner_event_count && !properties->owner_events148)return {CmFactoryStatus::dependency,0,true};
        for(unsigned j=0;j<properties->owner_event_count;++j)if(world.owner_event_manager_present)
            services.owner_event_141721fd0(body,*owner,record+0x14,properties->owner_events148[j]);
        if(p[0x188]==1){
            bool existing=false;
            for(unsigned j=0;j<services.owner_projectile_count(*owner);++j){unsigned id=services.owner_projectile_id(*owner,j);unsigned char flag=0;
                if(!services.projectile_flag459_1405ee0c0(id,flag))return {CmFactoryStatus::dependency,0,true};
                if(flag){existing=true;break;}
            }
            if(existing)owner_marker=1;
            else for(unsigned j=0;j<services.owner_detector_count(*owner);++j){bool accepted=false;
                if(!services.owner_detector_slote0(*owner,j,accepted))return {CmFactoryStatus::dependency,0,true};
                if(accepted){body[0x459]=1;owner_marker=1;break;}
            }
        }
    }
    bool native_owner=owner && (owner->flags94&0x8001u)==0x8001u;
    float distance=0.f;bool has_distance=false;
    if(native_owner){distance=owner->distance_b70;has_distance=true;}
    else if(gun && gun->vtable_key!=0x146da8458ull){distance=gun->distance374;has_distance=true;}
    if(has_distance && distance>0.f){if(!services.range_override_141419950(body,distance))return {CmFactoryStatus::dependency,0,true};}
    else{
        unsigned long long handle=cm_image_load<unsigned long long>(body,0x58);
        if(((unsigned(handle)&1u)|world.reference_epoch)!=cm_image_load<unsigned>(body,0x64)){services.refresh_owner(body);handle=cm_image_load<unsigned long long>(body,0x58);}
        const CmFactoryOwner* actual=(handle&~1ull)?services.factory_owner(handle&~1ull):nullptr;
        if((handle&~1ull) && !actual)return {CmFactoryStatus::dependency,0,true};
        cm_image_store(body,0x784,(actual?actual->range_multiplier15a4:1.f)*cm_image_load<float>(p,0x868));
    }
    if(owner)services.fuze_policy_1414197e0(body,owner->fuze1c40);
    if(gun && !record[0xd8] && gun->mount380){
        float dx=cm_image_load<float>(record,0x14)-world.camera147c9c100[0],dy=cm_image_load<float>(record,0x18)-world.camera147c9c100[1],dz=cm_image_load<float>(record,0x1c)-world.camera147c9c100[2];
        if((dz*dz+dy*dy)+dx*dx<1000000.f)services.near_camera_14169cc00(*gun,.05f); //1472b74c0; literal3d4ccccd
    }
    return {CmFactoryStatus::ok,0,true};
}
}
