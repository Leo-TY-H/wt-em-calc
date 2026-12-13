#pragma once
#include "optical_modes.h"
#include "ir_world_inertial.h"
namespace wt_sensor {
// Parent-owned bytes only. Controller state at native +180/+1d8/+230 belongs
// to the existing engine services; it is not recreated or zeroed by this port.
struct IrManagerState {unsigned char bytes[0x180];};
using IrDesignationRecord=IrWorldDesignation;
struct IrManagerContext {
    float old_body[14],body[14],auxiliary_value;
    bool suppress,provider_present;
    int counters[2];
    const IrDesignationRecord* designations;unsigned designation_count;
    // Original context +18/+20 and +28/+38, retained as explicit controller
    // inputs. Their production belongs to the flight-context adapter.
    const void* field18;const void* field20;float field28[4],field38[4];
};
struct IrInertialDirection {float direction[3],rate[3],distance,closure;};
struct IrOrientationRequest {
    float elapsed,range_squared,quaternion[4],omega[3],angles[2],context_value,dt;
};
struct IrGuidanceRequest {
    float elapsed,time_to_hit,range_squared,position[3],quaternion[4],velocity[3],feedback[3];
    float direction[3],angular_rate[3],navigation[3],dt;
    const IrManagerContext* context;
};
struct IrPropulsionRequest {float elapsed,position[3],velocity[3],time_to_hit,closure,dt;};
struct IrManagerServices {
    void* context;
    bool (*provider_ready)(void*); // Original provider virtual +40; do not cache calls.
    // 14550ab90: 0=no direction, 1=direction, 2=unimplemented dependency.
    unsigned (*inertial_direction)(void*,const float*,const unsigned char*,float,IrInertialDirection&);
    // Provider pose getters and 14550b4f0, exact call order. Mutates only the
    // supplied parent state; output is the helper's angles/rate, not guidance.
    unsigned (*provider_update)(void*,unsigned char*,const unsigned char*,const IrManagerContext&,
                               bool,float,float*,float*);
    unsigned (*seeker)(void*,unsigned char*,const float*,const float*,unsigned,
                       const OpticalDesignation&,bool,bool,float,signed char&,OpticalModeOutput&);
    void (*orientation)(void*,const IrOrientationRequest&,float*,float*,bool&);
    void (*guidance)(void*,const IrGuidanceRequest&,float*);
    void (*propulsion)(void*,const IrPropulsionRequest&,float*);
};
inline int ir_manager_signed(unsigned v){int result;__builtin_memcpy(&result,&v,4);return result;}
// 14402e7f4..14402e95e and inactive equivalent 14402df22..14402e049.
inline void ir_manager_lead(float* angles,const float* rate,const float* q,float gain){
    float x=q[0],y=q[1],z=q[2],w=q[3],rx2=rate[0]+rate[0];
    float xz=x*z,yw=y*w,first=(yw+xz)*rx2;
    float yz=(y+y)*z,nwx=(-2.f*w)*x;
    first=(nwx+yz)*rate[1]+first;
    float zz=z*z+z*z,zw=z*w,ww=(w*w+w*w)+(-1.f);
    first=(zz+ww)*rate[2]+first;
    float second=(zw-x*y)*rx2;
    second=second-((y*y+y*y)+ww)*rate[1];
    second=(nwx-yz)*rate[2]+second;
    angles[0]=second*gain+angles[0];angles[1]=angles[1]-first*gain;
}
// Complete parent choreography of 14402dc30..14402efeb. All child callbacks
// must be implemented for the selected path. Result 2 publishes no parent
// state. Providers/query services must read an immutable tick snapshot; an
// enclosing simulation transaction owns external controller/world rollback.
inline unsigned ir_manager_update(const unsigned char* flight,const unsigned char* optical,
        IrManagerState& state,const IrManagerContext& c,float elapsed,const IrManagerServices& service){
    if(!flight || !optical)return 2;
    if(c.provider_present && !service.provider_ready)return 2;
    if(flight[0x1f9]==1 && flight[0x204]>=2)return 2;
    if(flight[0x1f9]==1 && c.counters[flight[0x204]]<ir_manager_signed(image_word(flight,0x200)) && c.designation_count && !c.designations)return 2;
    IrManagerState work=state;auto* s=work.bytes;
    bool first_ready=c.provider_present?service.provider_ready(service.context):false;
    float dt=c.body[13]-c.old_body[13];bool tracking=false;
    float fins[2],orientation_aux[2],factors[4];
    __builtin_memcpy(fins,s+0x58,8);__builtin_memcpy(orientation_aux,s+0x60,8);__builtin_memcpy(factors,s+0x68,16);
    auto orientation=[&](float* angles,float* rate,float squared,bool& override){
        float gain=image_float(flight,0x20);
        if(gain>0.f && elapsed<image_float(flight,0x210)+image_float(flight,0x20c))ir_manager_lead(angles,rate,c.body+3,gain);
        IrOrientationRequest request{};request.elapsed=elapsed;request.range_squared=squared;
        __builtin_memcpy(request.quaternion,c.body+3,16);__builtin_memcpy(request.omega,c.body+10,12);__builtin_memcpy(request.angles,angles,8);
        request.context_value=c.auxiliary_value;request.dt=dt;override=false;
        service.orientation(service.context,request,fins,orientation_aux,override);
        __builtin_memcpy(s+0x58,fins,8);__builtin_memcpy(s+0x60,orientation_aux,8);
    };
    if(!s[8]){
        if(first_ready && flight[0x30]==1 && s[0x150]){
            if(!service.provider_update || !service.orientation)return 2;
            float angles[2]={0.f,0.f},rate[3]={0.f,0.f,0.f};
            if(service.provider_update(service.context,s,flight,c,false,dt,angles,rate)!=0)return 2;
            bool ignored;orientation(angles,rate,0.f,ignored);
        }
        image_float_set(s,0x50,0.f);__builtin_memset(s+0x58,0,8);image_word_set(s,0x80,0);s[0x3e]=0;
    }else{
        if(!service.seeker || !service.orientation)return 2;
        unsigned mode=image_word(s,0xd0);
        if(mode<2){
            bool begin=elapsed>image_float(flight,0x40);
            if(flight[0x30]==1 && s[0x150]){
                float d[3];for(unsigned j=0;j<3;++j)d[j]=(image_float(s,0x16c+4*j)+image_float(s,0x154+4*j))-c.body[j];
                float distance=(d[2]*d[2]+d[1]*d[1])+d[0]*d[0];
                float projection=d[2]*image_float(s,0xfc)+(d[1]*image_float(s,0xf8)+d[0]*image_float(s,0xf4));
                begin=begin && magnitude(projection)*projection>image_float(flight,0x110)*distance && distance<image_float(flight,0x44)*image_float(flight,0x44);
            }
            if(begin){mode=3;image_word_set(s,0xd0,mode);image_float_set(s,0xd4,c.body[13]);}
        }else if(mode==5 && c.body[13]-__builtin_truncf(c.body[13])<c.old_body[13]-__builtin_truncf(c.old_body[13])){
            mode=3;image_word_set(s,0xd0,mode);image_float_set(s,0xd4,c.body[13]);
        }
        bool second_ready=c.provider_present?service.provider_ready(service.context):false;
        // Read again after the provider getter, as the native function does.
        mode=image_word(s,0xd0);constexpr unsigned modes[6]={6,6,6,7,8,6};unsigned seeker_mode=mode<6?modes[mode]:0;
        float old[11],body[11];__builtin_memcpy(old,c.old_body,40);__builtin_memcpy(body,c.body,40);old[10]=c.old_body[13];body[10]=c.body[13];
        OpticalDesignation designation{};OpticalModeOutput observed{};float squared=0.f,time_to_hit=0.f,closure=0.f;
        bool provider=second_ready && flight[0x30]==1 && s[0x150]==1;
        if(provider){
            if(!service.inertial_direction || !service.provider_update)return 2;
            IrInertialDirection d{};unsigned result=service.inertial_direction(service.context,c.body,s+0x150,image_float(optical,0x98),d);
            if(result>1)return 2;
            designation.type=result?4:255;
            if(result){
                mode_body_direction(c.body+3,d.direction,designation.direction);mode_body_direction(c.body+3,d.rate,designation.rate);
                closure=d.closure;squared=d.distance*d.distance;
                if(magnitude(closure)>4.e-19f)time_to_hit=d.distance/closure;
            }
        }
        signed char part;__builtin_memcpy(&part,s+0xd8,1);image_word_set(s,0x80,0);
        unsigned result=service.seeker(service.context,s+0xe0,old,body,seeker_mode,designation,false,c.suppress,image_float(s,0xd4),part,observed);
        if(result!=0 || observed.observation.count>8)return 2;
        __builtin_memcpy(s+0xd8,&part,1);tracking=observed.tracking;
        image_word_set(s,0x80,observed.observation.count);
        for(unsigned j=0;j<observed.observation.count;++j)__builtin_memcpy(s+0x84+j*8,&observed.observation.reports[j],8);
        float angles[2],rate[3];__builtin_memcpy(angles,observed.angles,8);__builtin_memcpy(rate,observed.rate,12);
        if(provider){
            if(service.provider_update(service.context,s,flight,c,tracking,dt,angles,rate)!=0)return 2;
            if(tracking!=bool(s[0x4d]))__builtin_memset(rate,0,12);
        }else if(!tracking)__builtin_memset(rate,0,12);
        bool override;orientation(angles,rate,squared,override);
        if(!override){
            if(tracking || flight[0x30]==1){
                if(!service.guidance || !service.propulsion)return 2;
                IrGuidanceRequest request{};request.elapsed=elapsed;request.time_to_hit=time_to_hit;request.range_squared=squared;
                __builtin_memcpy(request.position,c.body,12);__builtin_memcpy(request.quaternion,c.body+3,16);__builtin_memcpy(request.velocity,c.body+7,12);
                float inverse=magnitude(dt)>4.e-19f?1.f/dt:0.f;
                for(unsigned j=0;j<3;++j)request.feedback[j]=(c.body[7+j]-c.old_body[7+j])*inverse;
                __builtin_memcpy(request.direction,s+0xf4,12);__builtin_memcpy(request.angular_rate,rate,12);__builtin_memcpy(request.navigation,c.body+7,12);request.dt=c.body[13]-c.old_body[13];request.context=&c;
                service.guidance(service.context,request,fins);__builtin_memcpy(s+0x58,fins,8);
                IrPropulsionRequest propulsion{};propulsion.elapsed=elapsed;__builtin_memcpy(propulsion.position,c.body,12);__builtin_memcpy(propulsion.velocity,c.body+7,12);
                propulsion.time_to_hit=time_to_hit;propulsion.closure=closure;propulsion.dt=dt;service.propulsion(service.context,propulsion,factors);__builtin_memcpy(s+0x68,factors,16);
            }else __builtin_memset(s+0x58,0,8);
        }
        image_float_set(s,0x50,observed.observation.strength);s[0x3e]=optical[0x7c];__builtin_memcpy(s+0x40,observed.observation.auxiliary,12);
    }
    int mode=ir_manager_signed(image_word(s,0xd0));
    if(tracking || (mode!=0 && flight[0x4c]!=1)){mode=4;image_word_set(s,0xd0,4);}
    else if(mode==4){mode=3;image_word_set(s,0xd0,3);image_float_set(s,0xd4,c.body[13]);}
    else if(mode==3 && !(image_float(optical,0x74)>image_float(optical,0x38))){mode=5;image_word_set(s,0xd0,5);}
    s[0x4c]=mode>=3;s[0x4d]=tracking;__builtin_memcpy(s+0x2c,s+0xf4,12);__builtin_memcpy(s+0x38,s+0x118,4);s[0x3c]=s[0x11c];
    if(flight[0x1f9]==1){
        unsigned char notification=0;unsigned short mask;__builtin_memcpy(&mask,flight+0x106,2);
        if(c.counters[flight[0x204]]<ir_manager_signed(image_word(flight,0x200))){
            for(unsigned j=0;j<c.designation_count;++j){const auto* r=c.designations[j].bytes;
                if(!(unsigned(mask)&(1u<<(image_word(r,0)&31))) || !r[0x10])continue;
                bool match=(flight[0x1fc]&1)?r[0x48]==1:r[0x4a]==s[0x178];
                if(match){notification=j<0x80000000u?8:0;break;}
            }
        }
        s[0x54]=notification;
    }
    state=work;return 0;
}
}
