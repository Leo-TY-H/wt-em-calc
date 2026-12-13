#pragma once
#include "signature.h"
namespace wt_sensor {
// 2.61.0.69 function 144150e80. Service results are explicit world inputs.
struct BandProperties {
    float gains[10], background_factor, cosine;
    u32 signature_type, offset_mask;
    bool allow_offset;
};
struct BandCache { float time; unsigned char valid, clear, background; };
struct BandOutput { float direction[3], distance, strength, cross, auxiliary[3]; u32 mask; };
struct BandCandidate { float direction[3], distance, strength, cross, auxiliary[3]; };
struct PartDirection { float direction[3], distance; };
struct BandServices {
    void* context;
    bool (*candidate)(void*,u32,float,float,float,float,BandCandidate&);
    int (*part_count)(void*);
    PartDirection (*part_direction)(void*,int,float);
    // Query result is the native service boolean. It is not renamed 'clear'.
    bool (*ray)(void*,const float*,const float*,float,float&);
    bool (*visibility)(void*,const float*,const float*,float,u32);
};
inline void copy3(float* dst,const float* src){for(unsigned i=0;i<3;++i)dst[i]=src[i];}
inline bool optical_band(const BandProperties& p,const float* frame,float start,float end,
                         signed char hint,signed char& part,BandCache& cache,
                         BandOutput& out,const BandServices& service,
                         float candidate_threshold=.009999999776482582f){
    float strongest=0.f,cross=0.f;u32 selected=0;
    for(unsigned i=0;i<10;++i){
        float gain=p.gains[i];if(4.999999873689376e-05f>gain)continue;
        u32 mask=(p.allow_offset?p.offset_mask:0)|(1u<<i);BandCandidate c{};
        // 144150f7b loads global147b2982c. The default preserves the prior
        // explicitly supplied .01 fixture domain; live callers pass its loader value.
        if(!service.candidate(service.context,mask,gain,candidate_threshold,start,end,c))continue;
        if(c.strength<=strongest)continue;
        copy3(out.direction,c.direction);out.distance=c.distance;copy3(out.auxiliary,c.auxiliary);
        strongest=c.strength;cross=c.cross;selected=mask;
    }
    if(!(strongest>0.f))return false;
    const float* origin=frame+9;
    if(cache.valid){
        if(part>=0 && service.part_count(service.context)>part){
            auto v=service.part_direction(service.context,part,end);copy3(out.direction,v.direction);out.distance=v.distance;
        }
    }else{
        cache.valid=1;cache.time=end;bool selected_ray=false;
        if(service.part_count(service.context)<=0){
            float distance=out.distance;
            selected_ray=service.ray(service.context,origin,out.direction,out.distance,distance);
        }else{
            if(part>=0 && service.part_count(service.context)>part){
                auto v=service.part_direction(service.context,part,end);float distance=v.distance;
                if(service.ray(service.context,origin,v.direction,v.distance,distance)){
                    copy3(out.direction,v.direction);out.distance=v.distance;selected_ray=true;
                }
            }
            if(!selected_ray && hint>=0 && part<0){
                int count=service.part_count(service.context);
                if(count<=0)return false; // inconsistent external service; native idiv cannot proceed
                int index=int(hint)%count;auto v=service.part_direction(service.context,index,end);float distance=v.distance;
                if(service.ray(service.context,origin,v.direction,v.distance,distance)){
                    copy3(out.direction,v.direction);out.distance=v.distance;
                    count=service.part_count(service.context);if(count<=0)return false;
                    part=static_cast<signed char>(int(hint)%count);selected_ray=true;
                }
            }
            if(!selected_ray){
                float a=frame[0],d=frame[1],g=frame[2],b=frame[3],e=frame[4],h=frame[5],c=frame[6],f=frame[7],i=frame[8];
                float det=((e*a)*i+(h*d)*c)+(f*b)*g;
                det=det-(((b*d)*i+(f*h)*a)+(e*g)*c);
                float inverse=1.f/det;
                float row0[3]={(g*f-d*i)*inverse,(i*a-g*c)*inverse,(c*d-f*a)*inverse};
                float row1[3]={(h*d-g*e)*inverse,(g*b-h*a)*inverse,(e*a-b*d)*inverse};
                float best=2147440000.f;
                for(int index=0;index<service.part_count(service.context);++index){
                    if(index==part)continue;
                    auto v=service.part_direction(service.context,index,end);
                    float y=(v.direction[0]*row0[0]+v.direction[1]*row0[1])+v.direction[2]*row0[2];
                    float z=(v.direction[0]*row1[0]+v.direction[1]*row1[1])+v.direction[2]*row1[2];
                    float score=z*z+y*y;if(score>best)continue;
                    float distance=v.distance;
                    if(service.ray(service.context,origin,v.direction,v.distance,distance)){
                        copy3(out.direction,v.direction);out.distance=v.distance;part=static_cast<signed char>(index);
                        selected_ray=true;best=score;
                    }
                }
            }
        }
        if(!selected_ray){cache.clear=0;cache.background=0;}
        else if(service.visibility(service.context,origin,out.direction,out.distance,1u<<(p.signature_type&31))){cache.clear=0;cache.background=0;}
        else{
            cache.clear=1;cache.background=0;
            if(.9990000128746033f>p.background_factor){
                float x=out.direction[0],y=out.direction[1],z=out.direction[2];
                float magnitude=__builtin_sqrtf(x*x+z*z);
                float inv=magnitude>3.99999987306209e-19f?1.f/magnitude:0.f;
                float nx=-x*inv,nz=inv*z;
                float v=(nx*x)-(nz*z),cs=p.cosine;
                float dz=z*cs,dy=cs*y,dx=x*cs;
                float sn=__builtin_sqrtf(1.f-cs*cs);y=y*sn;
                float alternative[3]={dx-y*nx,v*sn+dy,nz*y+dz};float distance=99000.f;
                if(!service.ray(service.context,origin,alternative,99000.f,distance))cache.background=1;
            }
        }
    }
    if(cache.clear!=1)return false;
    if(cache.background==1){strongest=strongest*p.background_factor;if(!(strongest>=1.f))return false;}
    out.strength=strongest;out.cross=cross;out.mask=selected;return true;
}
}
