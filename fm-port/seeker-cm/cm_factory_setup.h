#pragma once
#include "cm_factory_image.h"
#include "cm_factory_launch.h"
#include "cm_motion.h"
namespace wt_sensor {
struct CmSetupOwner {
    unsigned long long key;unsigned flags90,flags94;unsigned short kind8c;
    bool component10a8_present;float launch_factor_cd4,lifetime_factor_f2c,field15a0;
    float positioncf8[3];
};
struct CmSetupWorld {
    unsigned reference_epoch;unsigned char life_mode35,event_gate147c05368;
    unsigned long long local_player;
    float rocket_arcade_lifetime2814,field1f9c;
    unsigned char view_flag22c;float view_scalar228;
    bool event_object_present; //world+400 active index/array check already resolved.
    float inherited_lateral147b27c00;
};
struct CmSetupProperties {
    const unsigned char* bytes;unsigned size;
    //Native complete RocketProps image through+a58, with loaded scalar fields
    //and motor packet. Resource/guidance pointers are represented by stable keys.
};
struct CmSetupGeometry {
    const unsigned char* scalars; //104 bytes copied to body+150..1b7.
    const unsigned char* rows;unsigned row_count; //12-byte loaded Cy rows.
};
enum class CmSetupStatus {ok,property_dependency,geometry_dependency,operated_dependency,guidance_dependency,physics_dependency,math_dependency};
//Ordinary current-CM141416040 ordering. The optional operated/physics and
//guidance branches have native creation guards and are explicit dependencies.
//Allocation/resource, owner, presentation and event services preserve their
//native call sites. No game warnings or events are silently synthesized.
template<class Services> inline CmSetupStatus cm_setup_rocket(unsigned char* body,
        const CmSetupProperties& loaded,const CmSetupWorld& world,float birth,
        unsigned& shared_seed,const float* launch_table,bool fused,Services& services){
    if(!body || !loaded.bytes || loaded.size<0xa5c)return CmSetupStatus::property_dependency;
    const auto* p=loaded.bytes;
    if(p[0x84])return CmSetupStatus::operated_dependency;
    if(cm_image_load<unsigned long long>(p,0x160) || cm_image_load<unsigned long long>(body,0x6b8))return CmSetupStatus::guidance_dependency;
    if(cm_image_load<unsigned long long>(body,0x3d8))return CmSetupStatus::physics_dependency;
    auto refresh=[&](){unsigned long long handle=cm_image_load<unsigned long long>(body,0x58);
        if(((unsigned(handle)&1u)|world.reference_epoch)!=cm_image_load<unsigned>(body,0x64))services.refresh_owner(body);
    };
    refresh();unsigned long long owner_key=cm_image_load<unsigned long long>(body,0x58)&~1ull;
    const CmSetupOwner* owner=owner_key?services.owner(owner_key):nullptr;
    if(owner_key && !owner)return CmSetupStatus::property_dependency;
    //Native captures this resolved owner before the common initializer.
    services.initialize_common_14142f3c0(body,birth);
    CmSetupGeometry geometry{};
    if(!services.geometry_resource(cm_image_load<unsigned>(p,0xc),geometry) || !geometry.scalars ||
       (geometry.row_count && !geometry.rows))return CmSetupStatus::geometry_dependency;
    if(geometry.scalars!=body+0x150){
        __builtin_memcpy(body+0x150,geometry.scalars,104);
        //Preserve native count/capacity/reallocation in the table storage owner.
        if(!services.copy_geometry_rows(body,geometry.rows,geometry.row_count))return CmSetupStatus::geometry_dependency;
    }
    __builtin_memset(body+0x26c,0,12);cm_image_store(body,0x278,birth);
    bool owner_air_mask=owner && (owner->flags94&0x8001u)==0x8001u;
    bool owner_event=owner && (owner->flags90&0x100u);
    if(owner_air_mask && owner_event)services.counter_141663630(0x26);
    float original_position[3],original_q[4];__builtin_memcpy(original_position,body+0x244,12);__builtin_memcpy(original_q,body+0x250,16);
    float tiny_direction[3]={0.0000009999999974752427f,0.f,0.f}; //1472a9298
    if(original_q[0]!=0.f || original_q[1]!=0.f || original_q[2]!=0.f || original_q[3]!=0.f){
        float x=original_q[0],y=original_q[1],z=original_q[2],w=original_q[3];
        tiny_direction[0]=(w*w+x*x)*0.0000019999999949504854f+-0.0000009999999974752427f;
        tiny_direction[1]=(w*z+y*x)*0.0000019999999949504854f;
        tiny_direction[2]=(z*x-w*y)*0.0000019999999949504854f; //1472e6734/1472b88b8
    }
    if(body[0x148]==2){
        float owner_factor=owner_air_mask?owner->launch_factor_cd4:1.f;
        float q[4],velocity[3];__builtin_memcpy(q,body+0x250,16);__builtin_memcpy(velocity,body+0x260,12);
        unsigned source_seed=cm_image_load<unsigned>(body,0x45c);
        if(!cm_launch_quaternion(cm_image_load<float>(p,0x854),cm_image_load<float>(p,0xa54)*owner_factor,source_seed,shared_seed,launch_table,fused,q))return CmSetupStatus::math_dependency;
        __builtin_memcpy(body+0x250,q,16);
        CmLaunchVelocityProperties velocity_props{cm_image_load<unsigned>(p,0x670),cm_image_load<float>(p,0x678),p[0x848],cm_image_load<float>(p,0x84c),cm_image_load<float>(p,0x854),world.inherited_lateral147b27c00};
        if(!cm_launch_velocity(velocity_props,q,owner_factor*cm_image_load<float>(p,0xa50),cm_image_load<unsigned>(body,0x45c),shared_seed,launch_table,fused,velocity))return CmSetupStatus::math_dependency;
        __builtin_memcpy(body+0x260,velocity,12);
    }
    if(owner_event && (owner->kind8c==5 || owner->kind8c==3)){
        float scale=world.view_flag22c?1.f:world.view_scalar228*.5f+.5f;
        if(magnitude(scale)>=0x1p-23f)services.counter_141663630(0x28);
    }
    float lifetime,range=cm_image_load<float>(body,0x784);
    if(p[0x878]==1 && !(range<=0.f)){
        float vx=cm_image_load<float>(body,0x260),vy=cm_image_load<float>(body,0x264),vz=cm_image_load<float>(body,0x268);
        lifetime=range/(__builtin_sqrtf((vz*vz+vy*vy)+vx*vx)+.0010000000474974513f);
    }else{
        float value=cm_image_load<float>(p,0x860),scale=world.life_mode35?1.f:world.rocket_arcade_lifetime2814;
        lifetime=value>0.f?scale*value:300.f; //1472c2990
    }
    if(owner && owner->kind8c==5 && cm_image_load<unsigned short>(body,0x732)==14 && owner->component10a8_present)lifetime=lifetime*owner->lifetime_factor_f2c;
    cm_image_store(body,0x75c,lifetime);
    services.presentation_initialize_141416f00(body);
    if(owner_event && cm_image_load<float>(body,0x154)>world.field1f9c){
        shared_seed+=0x9e3779b9u;
        if(world.event_gate147c05368 && world.event_object_present && world.local_player)services.world_event_slotd8(0x200000);
    }
    if((!cm_image_load<unsigned>(p,0x670) || cm_image_load<float>(p,0x678)<=0.f) && cm_image_load<unsigned long long>(body,0x760)){
        bool local=owner && owner->key==world.local_player && ((unsigned(owner->kind8c)-3u)&0xfffdu)==0;
        services.start_effect_141ba9310(body,owner_event,local); //actual visual frame/velocity/caliber producer inside service.
    }
    body[0xb4]=0;body[0xa0]=1;cm_image_store(body,0x6c,0x3f800000u);cm_image_store(body,0xe0,0x3f800000u);
    cm_image_store(body,0x74,static_cast<unsigned short>(0));body[0x78]=1;cm_image_store(body,0x7c,0u);
    cm_image_store(body,0x94,0x3f800000ull);cm_image_store(body,0x90,0u);cm_image_store(body,0x88,0ull);cm_image_store(body,0x9c,0u);body[0xb8]=0;cm_image_store(body,0xd8,0u);
    __builtin_memset(body+0x11c,0,16);__builtin_memcpy(body+0xec,body+0x244,12);
    float velocity[3];__builtin_memcpy(velocity,body+0x260,12);
    if(!(magnitude(velocity[0])>=0x1p-23f || magnitude(velocity[1])>=0x1p-23f || magnitude(velocity[2])>=0x1p-23f))
        for(unsigned j=0;j<3;++j)velocity[j]=original_position[j]+tiny_direction[j];
    __builtin_memcpy(body+0xf8,velocity,12);
    if(!owner)__builtin_memset(body+0x104,0,24);
    else{__builtin_memcpy(body+0x104,owner->positioncf8,12);float angles[3];services.owner_angles_1431aef40(*owner,angles);__builtin_memcpy(body+0x110,angles,12);cm_image_store(body,0x78c,owner->field15a0);}
    __builtin_memset(body+0x120,0,12);
    if(p[0x945]==1){cm_image_store(body,0x790,0u);__builtin_memcpy(body+0x794,body+0x244,12);}
    cm_image_store(body,0x780,0u);
    if(owner && cm_image_load<unsigned>(p,0x940)!=0xffffffffu)services.cluster_owner_141416040(body,*owner);
    return CmSetupStatus::ok;
}
}
