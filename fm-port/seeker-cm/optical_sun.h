#pragma once
#include "optical_observation.h"
namespace wt_sensor {
struct SunEnvironment {bool present,disabled;float direction[3];u32 mask;float brightness,threshold,ray_scale;bool fused;};
struct SunRayService {void* context;bool (*ray)(void*,const float*,float*,float,float,float&,u32&);};
// IR observer prefix: 14414c5ed..c690, e04f..e0a9, eb95..ed73.
// The world provides weather state and the exact ray service. A required missing
// ray service returns 2 without changing output; no clear-sky guess is made.
inline unsigned infrared_sun(const unsigned char* p,const float* frame,const float* origin,
                              const SunEnvironment& world,const SunRayService& services,SunSignal& output){
    if(image_word(p,0)!=4)return 2;
    SunSignal out{{0.f,1.f,0.f},0.f,world.mask};
    if(world.present && !world.disabled && world.direction[1]>0.f){
        copy3(out.direction,world.direction);float cosine=world.direction[2]*frame[2]+(world.direction[1]*frame[1]+world.direction[0]*frame[0]);
        if(cosine>0.f){
            float gain=0.f;for(unsigned i=0;i<10;++i)if(world.mask&(1u<<i))gain=smax(gain,image_float(p,4+4*i));
            float sine=__builtin_sqrtf(smax(1.f-cosine*cosine,0.f));
            float widened=smin(sine*.008726535364985466f+cosine*.9999619126319885f,1.f),square=widened*widened,negative=square+(-1.f);
            float spread=response_exp(image_float(p,0x44)*negative,world.fused),cs=image_float(p,0x30);
            float core=square>magnitude(cs)*cs?1.f:response_exp(negative*1000000.f,world.fused);
            float strength=((gain*24034.501953125f)*world.brightness)*smax(core,spread);
            if(strength>world.threshold){
                if(!services.ray)return 2;
                float distance=10000.f;u32 identity=0;
                if(services.ray(services.context,origin,out.direction,20000.f,world.ray_scale,distance,identity))out.strength=strength;
            }
        }
    }
    output=out;return 0;
}
}
