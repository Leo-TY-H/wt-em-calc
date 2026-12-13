#pragma once
#include "optical_frame.h"
namespace wt_sensor {
inline float image_float(const unsigned char* p,unsigned offset){float v;__builtin_memcpy(&v,p+offset,4);return v;}
inline u32 image_word(const unsigned char* p,unsigned offset){u32 v;__builtin_memcpy(&v,p+offset,4);return v;}
inline void image_float_set(unsigned char* p,unsigned offset,float v){__builtin_memcpy(p+offset,&v,4);}
inline void image_word_set(unsigned char* p,unsigned offset,u32 v){__builtin_memcpy(p+offset,&v,4);}
struct ObservationReport {int id;float weight;};
struct ObservationOutput {float measurement[3],strength,auxiliary[3];u32 directional,count;ObservationReport reports[8];};
struct ObservationServices {
    void* context;
    unsigned count;
    bool (*sample)(void*,unsigned,const float*,float,float,signed char,signed char&,BandCache&,BandOutput&);
    int (*identity)(void*,unsigned);
};
struct SignalAggregate {float signal,distance,direction[3],auxiliary[3],rejected;};
struct SunSignal {float direction[3],strength;u32 mask;};
using DeferredSunProvider=const SunSignal* (*)(void*,const float*);
// Raw property/image offsets follow 14414ac50 and 14414c470. The caller supplies
// an already-enumerated source list and the resolved environment attenuation.
// Returns 2 for the separate cached-surface or resolution-group branches.
inline unsigned observe_unclustered(const unsigned char* props,unsigned char* state,
                                    const float* body,float dt,bool collect,signed char& part,
                                    float attenuation,float direction_threshold,
                                    ObservationOutput& out,const ObservationServices& services,const SunSignal* sun=nullptr,
                                    DeferredSunProvider sun_provider=nullptr,void* sun_context=nullptr){
    if(props[0x70] || state[0x3c])return 2;
    float angles[2]={image_float(state,12),image_float(state,16)},frame[12];optical_frame(body+3,angles,body,frame);
    float a=frame[0],d=frame[1],g=frame[2],b=frame[3],e=frame[4],h=frame[5],c=frame[6],f=frame[7],i=frame[8];
    float det=((e*a)*i+(h*d)*c)+(f*b)*g;det=det-(((b*d)*i+(f*h)*a)+(e*g)*c);float inverse=1.f/det;
    float rows[6]={(g*f-d*i)*inverse,(i*a-g*c)*inverse,(c*d-f*a)*inverse,
        (h*d-g*e)*inverse,(g*b-h*a)*inverse,(e*a-b*d)*inverse};
    SignalAggregate inside{},outside{};struct ReportSource{unsigned index;float inside,outside;};ReportSource reports[8];unsigned report_count=0;
    float widths[2]={image_float(state,44),image_float(state,48)},transparency=image_float(props,0x60);
    u32 reject_mask=image_word(props,0x64);float end=body[10],start=end-dt;BandCache cache;__builtin_memcpy(&cache,state+92,8);
    for(unsigned index=0;index<services.count;++index){
        BandOutput candidate{};
        bool accepted=services.sample(services.context,index,frame,start,end,static_cast<signed char>(state[0x51]),part,cache,candidate);
        __builtin_memcpy(state+92,&cache,8);if(!accepted)continue;
        if(candidate.cross>direction_threshold)out.directional=1;
        float y=(rows[0]*candidate.direction[0]+rows[1]*candidate.direction[1])+rows[2]*candidate.direction[2];
        float z=(rows[3]*candidate.direction[0]+rows[4]*candidate.direction[1])+rows[5]*candidate.direction[2];
        bool in_gate=magnitude(z)<widths[0] && magnitude(y)<widths[1];
        float strength=candidate.strength*attenuation;
        float weight_inside=strength*(in_gate?1.f:transparency),weight_outside=in_gate?0.f:strength;
        SignalAggregate* groups[2]={&inside,&outside};float weights[2]={weight_inside,weight_outside};
        for(unsigned k=0;k<2;++k){auto& group=*groups[k];float weight=weights[k];
            group.signal=group.signal+weight;group.distance=group.distance+candidate.distance*weight;
            for(unsigned j=0;j<3;++j){group.direction[j]=group.direction[j]+candidate.direction[j]*weight;group.auxiliary[j]=group.auxiliary[j]+candidate.auxiliary[j]*weight;}
            if(candidate.mask&reject_mask)group.rejected=group.rejected+weight;
        }
        if(collect && report_count<8)reports[report_count++]={index,in_gate?strength:0.f,in_gate?0.f:strength};
    }
    // 14414c470 enumerates/aggregates sources before issuing the Sun ray.
    // A live caller defers that service here; precomputed-fixture callers keep
    // their existing inputs and wire layout.
    if(sun_provider)sun=sun_provider(sun_context,frame);
    if(sun && sun->strength>.1f){
        // Sun gate at 14414ef73..14414f150: take cofactor dot products first,
        // then multiply by the inverse determinant (unlike ordinary sources).
        float sun_det=((e*a)*i+(h*d)*c)+(g*b)*f;
        sun_det=sun_det-(((h*a)*f+(b*d)*i)+(e*g)*c);float sun_inverse=1.f/sun_det;
        const float* v=sun->direction;
        float y=(((g*f-d*i)*v[0]+(i*a-g*c)*v[1])+(c*d-f*a)*v[2])*sun_inverse;
        float z=(((h*d-e*g)*v[0]+(g*b-h*a)*v[1])+(e*a-b*d)*v[2])*sun_inverse;
        bool in_gate=magnitude(z)<widths[0] && magnitude(y)<widths[1];
        float weight=sun->strength*(in_gate?1.f:transparency);
        auto add_sun=[&](SignalAggregate& group,float w){
            group.signal=group.signal+w;group.distance=1000000000.f*w+group.distance;
            for(unsigned j=0;j<3;++j)group.direction[j]=w*v[j]+group.direction[j];
            float size=w*8726535.f;for(unsigned j=0;j<3;++j)group.auxiliary[j]=group.auxiliary[j]+size;
            if(sun->mask&reject_mask)group.rejected=group.rejected+w;
        };
        add_sun(inside,weight);if(!in_gate)add_sun(outside,sun->strength);
    }
    bool use_inside=inside.signal>1.f;const auto& selected=use_inside?inside:outside;
    out.strength=smax(outside.signal,inside.signal);
    bool rejecting=selected.rejected>image_float(props,0x68)*selected.signal;
    float timer=rejecting?image_float(state,0x54)+dt:0.f;image_float_set(state,0x54,timer);
    float limit=image_float(props,0x40);limit=((limit+limit)*selected.distance)*image_float(props,0x34);
    bool accepted=selected.signal>1.f && (!rejecting || timer<=image_float(props,0x6c)) && selected.auxiliary[2]<limit && selected.auxiliary[1]<limit;
    out.measurement[0]=1.f;out.measurement[1]=0.f;out.measurement[2]=0.f;
    if(accepted){
        float inv=magnitude(selected.signal)>4.e-19f?1.f/selected.signal:0.f;
        // Current finalizer inverse rotation, 14414f446..f578.
        float x=body[3],y=body[4],z=body[5],w=body[6],nw=-2.f*w;
        float zx=x*(z+z),yz=(z+z)*y,xy=(x+x)*y,nyw=y*nw,nxw=x*nw,nzw=nw*z;
        float ww=(w*w+w*w)-1.f,xx=(x*x+x*x)+ww,yy=(y*y+y*y)+ww,zz=(z*z+z*z)+ww;
        const float* v=selected.direction;
        out.measurement[0]=((nyw+zx)*v[2]+(xy-nzw)*v[1])+xx*v[0];
        out.measurement[1]=((yz-nxw)*v[2]+(xy+nzw)*v[0])+yy*v[1];
        out.measurement[2]=zz*v[2]+((nxw+yz)*v[1]+(zx-nyw)*v[0]);
        for(unsigned j=0;j<3;++j)out.measurement[j]=out.measurement[j]*inv;normalize3(out.measurement,0);
        for(unsigned j=0;j<3;++j)out.auxiliary[j]=selected.auxiliary[j]*inv;
        image_float_set(state,0x38,selected.distance*inv);image_word_set(state,0x58,0xffffffffu);state[0x3c]=0;
        for(unsigned j=0;j<report_count;++j){const auto& r=reports[j];out.reports[out.count++]={services.identity(services.context,r.index),(use_inside?r.inside:r.outside)*inv};}
    }else if(image_float(state,0x34)>image_float(props,0xa8)){
        image_float_set(state,0x38,-1.f);image_word_set(state,0x58,0xffffffffu);
    }
    return accepted?1:0;
}
}
