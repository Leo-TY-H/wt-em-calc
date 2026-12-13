#pragma once
#include "radar_manager_factory.h"
#include "radar_manager_prelaunch.h"
#include "ir_world_sources.h"
namespace wt_sensor {
struct RadarPrelaunchContext {IrManagerContext flight;unsigned context_identity;unsigned char group_collector,query_option4,query_option6;};
struct RadarPrelaunchServices {
    void* context;bool (*provider_ready)(void*);bool (*prediction_allowed)(void*);
    IrWorldAimServices aim;IrWorldSourceServices world;
    unsigned (*assign_source_channel)(void*,unsigned char,bool);
    unsigned (*source_frame)(void*,const unsigned char*,const IrInertialState&,float,bool,RadarIllumination&);
    unsigned (*seeker)(void*,const unsigned char*,RadarTrackingState&,const RadarBodyFrame&,const RadarBodyFrame&,unsigned,
        const RadarDesignation&,const RadarIllumination&,int,float,bool,float,RadarModeOutput&);
};
struct RadarPrelaunchStepBindings {
    const unsigned char* flight;const RadarPrelaunchServices& services;
    bool prelaunch_illumination(const RadarParentProperties&,const RadarSeekerProperties&,const IrInertialProperties&,
            const IrInertialState& state,float time,bool predict,RadarIllumination& output){
        return services.source_frame && !services.source_frame(services.context,flight,state,time,predict,output);
    }
    bool mode(const RadarSeekerProperties&,RadarTrackingState& state,const RadarBodyFrame& previous,const RadarBodyFrame& body,
            unsigned mode,const RadarDesignation& designation,const RadarIllumination& source,bool suppress,float age,float epoch,RadarModeOutput& output){
        return services.seeker && !services.seeker(services.context,flight+0x80,state,previous,body,mode,designation,source,-1,age,suppress,epoch,output);
    }
};
//145522850..14552323b. Complete prelaunch parent. Mode50 performs the native
//prediction probe (when provider virtual10 permits it), then the ordinary
//mode1 update, preserving the prediction strength instead of the second call's.
inline unsigned radar_manager_prelaunch(const unsigned char* flight,unsigned bytes,RadarPrelaunchImage& state,
        const RadarPrelaunchContext& context,const RadarPrelaunchServices& services){
    if(!flight || bytes<0x49c)return 2;RadarSeekerProperties properties;RadarParentProperties parent;
    if(!radar_properties_view(flight+0x80,0x408,properties) || !radar_parent_properties_view(flight,0x80,parent))return 2;
    auto work=state;auto* s=work.bytes;const auto& c=context.flight;unsigned initial_channel=image_word(s,0xa8);
    if(initial_channel>=properties.mode_count)return 2;
    image_float_set(s,0x10,(image_float(flight,0x10c+initial_channel*0x1c0)+image_float(flight,0xf4+initial_channel*0x1c0))*.5f);
    auto clear=[&](){image_word_set(s,0x50,0);image_word_set(s,0x3c,0);state=work;return 0u;};
    if(!c.provider_present)return clear();if(!services.provider_ready)return 2;if(!services.provider_ready(services.context))return clear();
    IrWorldAim aim{};aim.bytes[0]=255;unsigned filter=properties.family==1?0xff1fu:properties.family==2?0xfeffu:0xff9fu;
    if(ir_world_select_aim(c.body,c.designations,c.designation_count,properties.designation_mask,filter&properties.designation_mask,aim,services.aim))return 2;
    const auto* a=aim.bytes;s[0x5c]=0;unsigned identity=image_word(a,0x58);
    if(identity!=0xffffffffu){IrWorldSource source;bool found=false;if(ir_world_lookup(identity,services.world,source,found))return 2;
        if(found){IrSceneQuery query{};query.family=properties.family;query.context_identity=context.context_identity;query.selection_flags=0x1e;query.option4=context.query_option4;query.option6=context.query_option6;query.target_radius_min=image_float(flight,0x88);
            bool accepted=false;if(ir_world_cached_eligible(identity,query,services.world,accepted))return 2;s[0x5c]=accepted;
        }
    }
    if(flight[0x459]==1){if(a[0]==255)return clear();if(flight[0x2f]==1 && image_word(s,0x50)==0)image_word_set(s,0x50,unsigned(flight[0x2e])*32u+48u);}
    if(ir_manager_signed(image_word(s,0x50))>0 && flight[0x2e]==0 && a[0x55]==0){
        if(!services.assign_source_channel || services.assign_source_channel(services.context,a[0x54],flight[0x84]!=0))return 2;
    }
    if(flight[0x2d]==1){IrInertialState navigation;__builtin_memcpy(&navigation,s+0xd0,44);float direction[3],rate[3],point[3],velocity[3];
        __builtin_memcpy(direction,s+0x70,12);__builtin_memcpy(rate,s+0x7c,12);__builtin_memcpy(point,a+0x3c,12);__builtin_memcpy(velocity,a+0x48,12);
        IrInertialDesignation request{c.body,c.body+7,direction,rate,point,velocity,image_word(s,0x50)==0x40 && flight[0x2c]!=0,
            s[0x8d]!=0,bool(unsigned(a[0]!=255)&a[0x28]),image_float(s,0x90),image_float(s,0x94),a[0x54]};
        ir_inertial_designate(navigation,request);__builtin_memcpy(s+0xd0,&navigation,44);
    }
    unsigned mode=0,flags=image_word(s,0x50);float now=c.body[13];
    if(flags==0x20){if(now-image_float(s,0x54)>image_float(flight,0x24)){flags=unsigned(flight[0x2e])*32u+48u;image_word_set(s,0x50,flags);image_float_set(s,0x54,now);}}
    else if(ir_manager_signed(flags)>0x4f && now-image_float(s,0x54)>image_float(flight,0x28)){flags=flight[0x2f]==1?unsigned(flight[0x2e])*32u+48u:0;image_word_set(s,0x50,flags);}
    if(flags==0x30)mode=3;else if(flags==0x40)mode=unsigned(flight[0x2c])+3;else if(flags==0x50)mode=1;
    RadarPrelaunchControl control;control.flags=flags;control.change_time=image_float(s,0x54);__builtin_memcpy(&control.seeker,s+0x68,88);__builtin_memcpy(&control.navigation,s+0xd0,44);
    IrInertialProperties nav;__builtin_memcpy(&nav,flight+0x488,20);RadarBodyFrame previous,body;
    __builtin_memcpy(&previous,c.old_body,40);previous.time=c.old_body[13];__builtin_memcpy(&body,c.body,40);body.time=c.body[13];RadarPrelaunchStepBindings bindings{flight,services};
    if(flags==0x50){
        if(!services.prediction_allowed)return 2;
        if(services.prediction_allowed(services.context)){
            const auto* q=c.old_body+3;float z=q[0]*q[2]-q[3]*q[1];z=z+z;float y=q[2]*q[3]+q[1]*q[0];y=y+y;float x=q[3]*q[3]+q[0]*q[0];x=(x+x)+(-1.f);
            float norm=__builtin_sqrtf((z*z+y*y)+x*x),inverse=norm>4.e-19f?1.f/norm:0.f,speed=image_float(flight,0x3c),scale=inverse*speed;
            float velocity_offset[3]={scale*x,y*scale,z*scale},position_offset[3];for(unsigned j=0;j<3;++j)position_offset[j]=(velocity_offset[j]*.5f+c.old_body[7+j])*image_float(flight,0x30);
            float direction[3];__builtin_memcpy(direction,a+0x10,12);float range=image_float(a,0x2c);
            if(flight[0x2d]==1 && s[0xd0]!=0){
                float closure=(a[0x28]&1)?-image_float(a,0x30):a[0x34]?image_float(a,0x38):0.f;closure=closure+speed;
                float beam=image_float(flight,0xf4+initial_channel*0x1c0),error=flight[0x48c]?0.f:image_float(flight,0x488)*.18260720372200012f; //14734c4d0
                float denominator=closure*beam+error,reach=magnitude(denominator)>4.e-19f?(beam*range)/denominator:0.f;reach=reach*closure;
                if(!(reach>=range-image_float(flight,0x34))){image_word_set(s,0x58,0);image_word_set(s,0x3c,flags);state=work;return 0;}
                float limit=smin(closure*(-3.f)+range,reach),projected[3]={limit*direction[0],direction[1]*limit,direction[2]*limit}; //1472a9248
                float required=(projected[2]*direction[2]+projected[1]*direction[1])+projected[0]*direction[0];
                float travel=(direction[2]*position_offset[2]+direction[1]*position_offset[1])+direction[0]*position_offset[0];
                if(required>travel)__builtin_memcpy(position_offset,projected,12);
            }
            float dx=direction[0]*range-position_offset[0],dy=direction[1]*range-position_offset[1],dz=direction[2]*range-position_offset[2];
            float bias=__builtin_sqrtf((dz*dz+dy*dy)+dx*dx)-range;RadarModeOutput probe{};
            if(!radar_prelaunch_step(parent,properties,nav,aim,2,previous,body,position_offset,velocity_offset,bias,speed,control.change_time,c.suppress,control,probe,bindings))return 2;
            image_float_set(s,0x58,probe.strength);
        }
    }
    const float zero[3]={0.f,0.f,0.f};RadarModeOutput observed{};
    if(!radar_prelaunch_step(parent,properties,nav,aim,mode,previous,body,zero,zero,0.f,0.f,control.change_time,c.suppress,control,observed,bindings))return 2;
    __builtin_memcpy(s+0x68,&control.seeker,88);__builtin_memcpy(s+0xd0,&control.navigation,44);
    if(flags!=0x50)image_float_set(s,0x58,observed.strength);
    if(ir_manager_signed(flags)>0x2f && flags!=0x50){flags=unsigned(observed.tracking)*16u+48u;image_word_set(s,0x50,flags);}
    __builtin_memcpy(s+0x1c,s+0x70,12);unsigned range_offset=(flags==0x40 && !(context.group_collector&1))?0xb0:0x90;
    image_word_set(s,0x28,image_word(s,range_offset));image_word_set(s,0x44,image_word(s,0x58));image_word_set(s,0x3c,flags);s[0x49]=flight[0x458];image_word_set(s,0x4c,image_word(s,0xa4));state=work;return 0;
}
}
