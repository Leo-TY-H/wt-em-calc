#pragma once
#include "seeker_designation.h"
#include "optical_observation.h"
namespace wt_sensor {
struct OpticalDesignation {u32 type;float direction[3],rate[3];};
struct OpticalModeSettings {bool authored_rate,predict;float visibility_timeout;};
struct OpticalModeOutput {float angles[2],rate[3];bool tracking;ObservationOutput observation;};
struct OpticalModeServices {
    void* context;
    bool (*observe)(void*,unsigned char*,const float*,float,bool,bool,bool,signed char&,ObservationOutput&);
};
inline SharedState mode_shared(const unsigned char* state){SharedState s;__builtin_memcpy(&s,state+12,32);return s;}
inline void mode_shared_store(unsigned char* state,const SharedState& s){__builtin_memcpy(state+12,&s,32);}
// Parent's inline inverse rotation, 144152175..285 and equivalent mode branches.
inline void mode_body_direction(const float* q,const float* u,float* v){
    float x=q[0],y=q[1],z=q[2],w=q[3],nw=-2.f*w;
    float a=x*(z+z),b=(z+z)*y,c=nw*z,d=y*nw,e=x*nw,f=(x+x)*y;
    float ww=(w*w+w*w)+(-1.f),xx=(x*x+x*x)+ww,yy=(y*y+y*y)+ww,zz=(z*z+z*z)+ww;
    v[2]=zz*u[2]+((e+b)*u[1]+(a-d)*u[0]);
    v[1]=((b-e)*u[2]+(f+c)*u[0])+yy*u[1];
    v[0]=((d+a)*u[2]+(f-c)*u[1])+xx*u[0];
}
// 144151df0..144153f02, ordinary modes (surfaceAsTarget != 1 and no wide
// spiral scan). Observation is an explicit ordered service. Status 2 identifies
// a separate mechanism and leaves inputs/outputs unchanged.
inline unsigned optical_mode_update(const unsigned char* p,unsigned char* state,const float* old_body,
        const float* body,unsigned mode,const OpticalDesignation& designation,u32 additional_mask,
        bool query,bool suppress,signed char& part,const OpticalModeSettings& settings,
        OpticalModeOutput& out,const OpticalModeServices& services){
    float dt=body[10]-old_body[10];bool reset=mode==0 || dt<1.e-5f;
    if(!reset && ((mode==4 || mode==5 || mode==7) && p[0x54]==1))return 2;
    if(!reset && mode==7 && image_float(p,0x74)>image_float(p,0x38))return 2;
    SharedProperties properties;__builtin_memcpy(&properties,p+0x84,36);
    auto get=[&](){return mode_shared(state);};auto put=[&](const SharedState& s){mode_shared_store(state,s);};
    auto widths=[&](){image_float_set(state,44,image_float(p,0x34));image_float_set(state,48,image_float(p,0x34));};
    auto park=[&](){auto s=get();s.angles[0]=properties.park[0];s.angles[1]=properties.park[1];optical_boresight(body+3,s.angles,s.direction);for(unsigned j=0;j<3;++j)s.rate[j]=0.f;put(s);widths();};
    auto pre_slew=[&](bool lock,bool authored){auto s=get();float local[3];mode_body_direction(body+3,s.direction,local);shared_slew(properties,local,s.angles,dt,lock,authored);put(s);};
    auto coast=[&](bool lock){auto s=get();shared_update(properties,body+3,nullptr,s,dt,lock,settings.authored_rate,true);put(s);};
    auto allowed=[&](unsigned at){unsigned short mask;__builtin_memcpy(&mask,p+at,2);return ((u32(mask)|additional_mask)>>(designation.type&31))&1;};
    auto designate=[&](){widths();auto s=get();bool accepted=shared_designate(properties,body+3,designation.direction,designation.rate,s,true);put(s);return accepted;};
    auto surface=[&](bool accepted){state[0x3c]=0;if(accepted)__builtin_memset(state+0x40,0,12);};
    auto observe=[&](bool collect,bool surface_option){return !suppress && services.observe(services.context,state,body,dt,collect,query,surface_option,part,out.observation);};
    auto report_state=[&](){auto s=get();__builtin_memcpy(out.angles,s.angles,8);__builtin_memcpy(out.rate,s.rate,12);};
    auto filter=[&](bool available,bool lock){
        auto s=get();shared_update(properties,body+3,out.observation.measurement,s,dt,lock,settings.authored_rate,!available);put(s);
        if(available){float distance=image_float(state,56),inverse=magnitude(distance)>4.e-19f?1.f/distance:0.f;
            image_float_set(state,44,smin(smax((out.observation.auxiliary[2]*inverse)*.5f,image_float(p,0x5c)),image_float(p,0x34)));
            image_float_set(state,48,smin(smax((out.observation.auxiliary[1]*inverse)*.5f,image_float(p,0x5c)),image_float(p,0x34)));}
        report_state();
    };
    auto reseed=[&](){auto s=get();float zero[3]={0.f,0.f,0.f};shared_reseed(properties,body+3,out.observation.measurement,zero,s);put(s);};
    state[0x51]=mode==7?state[0x64]:255;out.tracking=false;
    for(unsigned j=0;j<3;++j){out.rate[j]=0.f;out.observation.auxiliary[j]=0.f;}
    out.observation.strength=0.f;out.observation.directional=0;out.observation.count=0;
    if(reset){image_float_set(state,52,0.f);park();image_float_set(state,56,-1.f);state[60]=0;image_word_set(state,88,0xffffffffu);}
    else if(mode==1 || mode==2){if(allowed(0x7e))designate();else park();}
    else if(mode==3){
        state[0x60]=0;unsigned char saved[80];__builtin_memcpy(saved,state+12,80);out.tracking=observe(false,false);__builtin_memcpy(state+12,saved,80);
    }else if(mode==6){
        if(allowed(0x7e))designate();else{pre_slew(false,false);coast(false);}
    }else if(mode==4 || mode==7){
        state[0x60]=0;bool admitted=true;
        if(allowed(0x7e)){admitted=designate();surface(admitted);}
        else if(mode==4)park();else{pre_slew(false,false);coast(false);}
        bool available=observe(false,admitted);
        if(available){
            reseed();
            if(mode==7)filter(true,false);
            else{
                // Acquisition mode 4 computes .5/range before multiplication;
                // the shared wrapper used by other modes computes 1/range first.
                float distance=image_float(state,56),inverse=magnitude(distance)>4.e-19f?.5f/distance:0.f;
                auto s=get();shared_update(properties,body+3,out.observation.measurement,s,dt,true,settings.authored_rate,false);put(s);
                image_float_set(state,44,smin(smax(out.observation.auxiliary[2]*inverse,image_float(p,0x5c)),image_float(p,0x34)));
                image_float_set(state,48,smin(smax(out.observation.auxiliary[1]*inverse,image_float(p,0x5c)),image_float(p,0x34)));report_state();
            }
            image_float_set(state,52,0.f);out.tracking=true;
        }else image_float_set(state,52,dt+image_float(state,52));
    }else if(mode==5 || mode==8){
        if(settings.visibility_timeout+image_float(state,92)<body[10])state[96]=0;
        pre_slew(mode==5,mode==5 && settings.authored_rate);
        if(mode==5 && allowed(0x80)){
            bool admitted=designate();surface(admitted);
            if(observe(false,admitted)){image_float_set(state,52,0.f);out.tracking=true;}
            else{float gap=dt+image_float(state,52);image_float_set(state,52,gap);out.tracking=gap<image_float(p,0xa8) || suppress;}
        }else{
            SharedState saved=get();if(settings.predict)coast(mode==5);
            bool available=observe(mode==8 || settings.predict,true);
            if(settings.predict)put(saved);
            if(available && image_float(state,52)>image_float(p,0xac))reseed();
            if(mode==8)image_float_set(state,52,available?0.f:image_float(state,52)+dt);
            filter(available,mode==5);
            if(mode==5)image_float_set(state,52,available?0.f:dt+image_float(state,52));
            out.tracking=available || image_float(state,52)<image_float(p,0xa8) || suppress;
        }
    }
    if(!out.tracking)part=-1;return 0;
}
}
