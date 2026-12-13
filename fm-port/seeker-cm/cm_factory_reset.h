#pragma once
#include "cm_factory_image.h"
namespace wt_sensor {
struct CmResetResource {unsigned long long key,model50;unsigned auxiliary20;};
struct CmResetModel {unsigned long long key,owned1b0;float square170,square174,bound_min78,bound_max84;};
struct CmResetProperties {
    const unsigned char* bytes;unsigned size;
    const unsigned long long* entries130;unsigned entry_count;
};
struct CmResetWorld {unsigned reference_epoch;float atmosphere_cap,density;};
inline void cm_reset_body_record(unsigned char* body,float density){
    __builtin_memset(body,0,56);cm_image_store(body,12,0x3f800000u);cm_image_store(body,52,0xbf800000u);
    __builtin_memset(body+0x40,0,16);body[0x50]=0;__builtin_memset(body+0x54,0,8);cm_image_store(body,0x5c,density);
    __builtin_memset(body+0x64,0,16);__builtin_memset(body+0x71,0,8);
    //Native preserves seed/random, translation/padding, surface_depth and the
    //last three bytes. This reset is not a memset of the entire124-byte body.
}
template<class Services> inline void cm_reset_auxiliary(unsigned char* body,Services& services){
    int index=cm_image_load<int>(body,0x700);auto resource=cm_image_load<unsigned long long>(body,0x6e8);
    if(index>=0 && !resource)return;
    if(index>=0)services.detach_1440541d0(resource,body+0x6f8);
    cm_image_store(body,0x700,0xffffffffu);auto object=cm_image_load<unsigned long long>(body,0x6f8);
    if(object){services.destroy_1435799e0(object);services.free_146c07c8c(object);cm_image_store(body,0x6f8,0ull);}
    cm_image_store(body,0x6f0,0ull);
}
//Complete logical14141de80..14141e60e. The resource/model/effect calls use
//explicit services, with missing dependencies distinct from native null rows.
//The successful property bind invokes this reset after the fresh constructor;
//each invocation consumes exactly its final shared draw, plus any draws made
//by explicitly executed child services. It does not re-seed the global stream.
template<class Services> inline bool cm_reset_rocket(unsigned char* body,const CmResetProperties* properties,
        const CmResetWorld& world,unsigned& shared_seed,Services& services){
    if(!body || (properties && (!properties->bytes || properties->size<0x2a4 ||
       (properties->entry_count && !properties->entries130))))return false;
    body[0xb4]=0;body[0xa0]=1;cm_image_store(body,0x6c,0x3f800000u);cm_image_store(body,0xe0,0x3f8000003f800000ull);
    cm_image_store(body,0x74,static_cast<unsigned short>(0));body[0x78]=1;cm_image_store(body,0x7c,0u);
    cm_image_store(body,0x94,0x3f800000ull);cm_image_store(body,0x90,0u);cm_image_store(body,0x88,0ull);cm_image_store(body,0x9c,0u);body[0xb8]=0;cm_image_store(body,0xd8,0u);__builtin_memset(body+0x11c,0,16);
    float density=cm_constructor_density(world.atmosphere_cap,world.density);
    cm_reset_body_record(body+0x244,density);cm_reset_body_record(body+0x1c8,density);cm_reset_body_record(body+0x2c0,density);
    cm_image_store(body,0x730,0xffffffffu);cm_image_store(body,0x710,0xbf80000000000000ull);cm_image_store(body,0x71c,0xbf800000u);cm_image_store(body,0x3ec,0xbf800000u);cm_image_store(body,0x34c,0ull);
    cm_reset_auxiliary(body,services);
    cm_image_store(body,0x718,0u);body[0x734]=0;__builtin_memset(body+0x60c,0,36);__builtin_memset(body+0x630,0,16);cm_image_store(body,0x630,0x3f800000u);
    cm_image_store(body,0x340,0xffffffffu);body[0x344]=0xff;cm_image_store(body,0x348,cm_image_load<unsigned>(body,0x348)+1u);
    cm_image_store(body,0x4d0,0u);cm_image_store(body,0x4c8,0ull);cm_image_store(body,0x4d4,world.reference_epoch);cm_image_store(body,0x4d8,0xffffffff00000000ull);body[0x4e0]=0xff;cm_image_store(body,0x4e4,15u);cm_image_store(body,0x4e8,0ull);body[0x4f0]=0;
    const unsigned invalid_words[]={0x5e0u,0x534u,0x4f8u,0x4fcu,0x500u,0x504u,0x540u,0x544u,0x548u,0x54cu,0x5c0u};for(unsigned offset:invalid_words)cm_image_store(body,offset,0xffffffffu);
    cm_image_store(body,0x518,0xffffffffffffffffull);cm_image_store(body,0x514,static_cast<unsigned short>(0xffff));cm_image_store(body,0x4c0,static_cast<unsigned short>(0xffff));cm_image_store(body,0x508,0x7fffffffu);cm_image_store(body,0x50c,0x7fffffffffffffffull);
    const unsigned zero_words[]={0x520u,0x4f4u,0x53cu,0x538u,0x550u,0x6c0u,0x6b0u};for(unsigned offset:zero_words)cm_image_store(body,offset,0u);
    __builtin_memset(body+0x524,0,16);cm_image_store(body,0x568,0ull);body[0x5c4]=0;body[0x5dc]=1;body[0x6e0]=0;body[0x46a]=0;
    auto attached=cm_image_load<unsigned long long>(body,0x6b8);if(attached)services.destroy_attached_slot0(attached,1);
    cm_image_store(body,0x6b8,0ull);__builtin_memset(body+0x3b4,0,32);cm_image_store(body,0x3c4,0x3f800000u);
    cm_image_store(body,0x674,0u);__builtin_memset(body+0x67c,0,16);__builtin_memset(body+0x686,0,16);__builtin_memset(body+0x698,0,16);cm_image_store(body,0x6a8,0ull);
    cm_image_store(body,0x458,static_cast<unsigned short>(1));body[0x70]=0;__builtin_memset(body+0x374,0,16);__builtin_memset(body+0xec,0,48);
    if(!properties)body[0x5ee]&=0xfe;
    else{
        const auto* p=properties->bytes;cm_image_store(body,0x50,cm_image_load<unsigned>(p,0xc));
        auto model_key=cm_image_load<unsigned long long>(body,0x3e0);
        if(model_key){
            CmResetModel model{};if(!services.model(model_key,model))return false;
            if(model.owned1b0)services.allocator_free_slot40(model.owned1b0);
            services.destroy_model_1436fdbf0(model_key);services.destroy_model_1436f90e0(model_key);services.free_146c07c8c(model_key);cm_image_store(body,0x3e0,0ull);
        }
        const CmResetResource* resource=nullptr;
        if(!services.resource_147bbd4e8(cm_image_load<unsigned>(body,0x50),resource))return false;
        if(resource){
            if(!resource->model50)cm_image_store(body,0x3e0,0ull);
            else{
                CmResetModel model{};if(!services.clone_model_14058f9d0(resource->model50,1,0,model))return false;cm_image_store(body,0x3e0,model.key);
                if(model.key){
                    float x=__builtin_sqrtf(model.square170),y=__builtin_sqrtf(model.square174);
                    if(model.square170<=0.f)x=0.f;if(model.square174<=0.f)y=0.f;
                    cm_image_store(body,0x3f0,x);cm_image_store(body,0x3f4,y);cm_image_store(body,0x3f8,(model.bound_max84-model.bound_min78)*.5f);
                }
            }
        }
        auto auxiliary=cm_image_load<unsigned long long>(body,0x708);
        if(auxiliary){cm_image_store(body,0x708,0ull);services.destroy_1435799e0(auxiliary);services.free_146c07c8c(auxiliary);}
        cm_reset_auxiliary(body,services);
        if(!services.resource_147bbd4e8(cm_image_load<unsigned>(body,0x50),resource))return false;
        if(resource && !services.resource_auxiliary_14141e660(body,resource->auxiliary20))return false;
        if(cm_image_load<unsigned long long>(body,0x738))for(unsigned j=0;j<properties->entry_count;++j)
            services.helper_entry_141c68380(cm_image_load<unsigned long long>(body,0x738),properties->entries130[j]);
        body[0x740]=0;unsigned char old=body[0x5ee];body[0x5ee]=old&0xfe;
        if(!(4.e-19f>=cm_image_load<float>(p,0x2a0))){cm_image_store(body,0x5f0,static_cast<unsigned short>(0));body[0x5ee]=old|1;}
    }
    shared_seed+=0x9e3779b9u;cm_image_store(body,0x45c,weapon_hash_word(shared_seed)>>1);return true;
}
}
