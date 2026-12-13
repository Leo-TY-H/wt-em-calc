#pragma once
#include "optical_modes.h"
namespace wt_sensor {
// 1441519b6..144151a9a. External caller-owned 32-bit state; no invented seed.
// Increment, unsigned 64-bit product and xor-fold retain the original widths.
inline u32 seeker_random_word(u32& seed){
    seed+=0x9e3779b9u;u32 mixed=seed^(seed>>16);
    unsigned long long product=static_cast<unsigned long long>(mixed)*0x21f0aaadu;
    return static_cast<u32>(product)^static_cast<u32>(product>>32);
}
inline float seeker_random_signed(u32& seed){
    float v=fvalue(0x3f800000u|(seeker_random_word(seed)>>9));return (v+v)+(-3.f);
}
struct PointRayService {
    void* context;
    bool (*ray)(void*,const float*,const float*,float,float,float&,u32&);
    float ray_scale;
};
// 144151960..144151de4. One random draw always sets the 7-bit subpart hint;
// cached-surface flag == 1 consumes three more, including when pointError is 0.
// The parent owns when this routine runs and supplies the shared seed. This is
// not automatically a once-per-tick operation. Missing ray service returns 2
// with state/seed unchanged; a successful invocation returns 0.
inline unsigned optical_point_jitter(const unsigned char* p,unsigned char* state,const float* body,
                                     u32& seed,const PointRayService& service){
    unsigned char image[104];__builtin_memcpy(image,state,104);u32 next=seed;
    image[100]=static_cast<unsigned char>(seeker_random_word(next)>>25);
    if(image[60]==1){
        float point[3],direction[3];float error=image_float(p,0x58);
        for(unsigned j=0;j<3;++j){point[j]=seeker_random_signed(next)*error+image_float(image,64+4*j);image_float_set(image,64+4*j,point[j]);direction[j]=point[j]-body[j];}
        float length=__builtin_sqrtf((direction[2]*direction[2]+direction[1]*direction[1])+direction[0]*direction[0]);
        if(length>1.f){
            if(!service.ray)return 2;
            float inverse=1.f/length;for(unsigned j=0;j<3;++j)direction[j]=direction[j]*inverse;
            float distance=length;u32 identity=0;
            bool result=service.ray(service.context,body,direction,length,service.ray_scale,distance,identity);
            if(!result)for(unsigned j=0;j<3;++j)image_float_set(image,64+4*j,direction[j]*distance+body[j]);
            float local[3];mode_body_direction(body+3,direction,local);
            float rate[3]={(body[8]*direction[2]-body[9]*direction[1])*inverse,
                (direction[0]*body[9]-body[7]*direction[2])*inverse,
                (body[7]*direction[1]-body[8]*direction[0])*inverse};
            SharedProperties properties;__builtin_memcpy(&properties,p+0x84,36);auto s=mode_shared(image);shared_designate(properties,body+3,local,rate,s,true);mode_shared_store(image,s);
        }
    }
    __builtin_memcpy(state,image,104);seed=next;return 0;
}
}
