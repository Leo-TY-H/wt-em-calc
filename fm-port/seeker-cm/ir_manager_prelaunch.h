#pragma once
#include "ir_manager.h"
#include "ir_world_designation.h"
#include "ir_world_sources.h"
namespace wt_sensor {
struct IrPrelaunchState {unsigned char bytes[0x118];unsigned property_offset;};
struct IrPrelaunchContext {IrManagerContext flight;unsigned context_identity,selector;unsigned char inputcc,inputcd;};
struct IrPrelaunchSettings {unsigned additional_mask;float additional_time,lock_hold;unsigned char query_option4,query_option6;};
struct IrPrelaunchServices {
    void* context;bool (*provider_ready)(void*);
    IrWorldAimServices aim;IrWorldSourceServices world;
    unsigned (*seeker)(void*,const unsigned char*,unsigned char*,const float*,const float*,unsigned,
                      const OpticalDesignation&,bool,bool,float,signed char&,OpticalModeOutput&,unsigned);
};
//14402b450..14402c755. The launcher owns property pointers and input command
//production. property_offset is the active optical packet offset in flight
//properties; raw native pointers remain opaque bytes in this portable view.
inline unsigned ir_manager_prelaunch(const unsigned char* flight,IrPrelaunchState& state,
        const IrPrelaunchContext& context,const IrPrelaunchSettings& settings,const IrPrelaunchServices& services){
    if(!flight)return 2;IrPrelaunchState work=state;auto* s=work.bytes;const auto& c=context.flight;
    if(!c.provider_present){image_word_set(s,0x3c,0);state=work;return 0;}
    if(!services.provider_ready)return 2;
    if(!services.provider_ready(services.context)){image_word_set(s,0x3c,0);state=work;return 0;}
    if(!services.seeker || (work.property_offset!=0x88 && work.property_offset!=0x140))return 2;
    const unsigned char* optical=flight+work.property_offset;unsigned short mask;__builtin_memcpy(&mask,optical+0x7e,2);
    unsigned extra=flight[0x81]?settings.additional_mask:0;IrWorldAim aim{};aim.bytes[0]=255;
    if(ir_world_select_aim(c.body,c.designations,c.designation_count,unsigned(mask)|extra,unsigned(mask)|extra,aim,services.aim))return 2;
    const auto* a=aim.bytes;s[0x6c]=0;unsigned identity=image_word(a,0x58);
    if(identity!=0xffffffffu){
        IrWorldSource source{};bool found=false;if(ir_world_lookup(identity,services.world,source,found))return 2;
        if(found){IrSceneQuery query{};query.family=image_word(flight,0x88);query.context_identity=context.context_identity;
            query.selection_flags=0x1e;query.option4=settings.query_option4;query.option6=settings.query_option6;query.target_radius_min=image_float(flight,0xd8);
            bool accepted;if(ir_world_cached_eligible(identity,query,services.world,accepted))return 2;s[0x6c]=accepted;
        }
    }
    auto mode=[&](){return image_word(s,0x58);};auto set_mode=[&](unsigned value){image_word_set(s,0x58,value);};
    auto ready_mode=[&](){unsigned type=image_word(flight,0x38);return type==2?0x31u:type==1?0x50u:0x30u;};
    if(flight[0x105]){
        if(a[0]==255){set_mode(0);image_word_set(s,0x3c,0);state=work;return 0;}
        if(flight[0x3c]==1 && mode()==0)set_mode(ready_mode());
    }
    OpticalDesignation designation{};designation.type=a[0];float direction[3],rate[3];__builtin_memcpy(direction,a+0x10,12);__builtin_memcpy(rate,a+0x1c,12);
    //14402b745..7a2 and7bf..826 preserve the mode helper's grouping,
    //including Z = zTerm + (yTerm + xTerm), not the INS updater's grouping.
    mode_body_direction(c.body+3,direction,designation.direction);mode_body_direction(c.body+3,rate,designation.rate);
    float old[11],body[11];__builtin_memcpy(old,c.old_body,40);__builtin_memcpy(body,c.body,40);old[10]=c.old_body[13];body[10]=c.body[13];
    OpticalModeOutput observed{};
    auto seek=[&](unsigned seeker_mode,const float* previous,const float* current,signed char& part,unsigned additional){
        return services.seeker(services.context,optical,s+0x70,previous,current,seeker_mode,designation,true,c.suppress,image_float(s,0x5c),part,observed,additional);
    };
    if(flight[0x13c]==1){
        if(context.selector==0){
            signed char part=-1;optical=flight+0x88;if(seek(3,old,body,part,0))return 2;float first=observed.observation.strength;
            optical=flight+0x140;if(seek(3,old,body,part,0))return 2;s[0x64]=observed.observation.strength<=first;
        }else if(context.selector==1)s[0x64]=1;else if(context.selector==2)s[0x64]=0;
        work.property_offset=s[0x64]&1?0x88:0x140;optical=flight+work.property_offset;
        image_word_set(s,0x18,image_word(optical,0x8c));float cosine=image_float(optical,0x30),sine=__builtin_sqrtf(1.f-cosine*cosine);
        image_float_set(s,0xc,sine);image_float_set(s,0x10,sine);__builtin_memcpy(s+0x40,optical+0x80,2);
    }
    if(flight[0x30]==1){
        IrInertialState navigation;__builtin_memcpy(&navigation,s+0xe0,44);unsigned short allowed;__builtin_memcpy(&allowed,optical+0x7e,2);
        float d[3],point[3],velocity[3];__builtin_memcpy(d,s+0x84,12);__builtin_memcpy(point,a+0x3c,12);__builtin_memcpy(velocity,a+0x48,12);
        IrInertialDesignation request{c.body,c.body+7,d,d,point,velocity,mode()==0x40 && flight[0x4d]!=0,false,
            bool((allowed>>(image_word(a,0)&31)&1) & a[0x28]),0.f,0.f,a[0x54]};
        ir_inertial_designate(navigation,request);__builtin_memcpy(s+0xe0,&navigation,44);
    }
    bool direct=false,predict=false;unsigned current=mode();float now=c.body[13];
    if(flight[0x3c]==1){
        if(current==0x21 && now-image_float(s,0x60)>settings.lock_hold){set_mode((image_word(flight,0x38)==2)|0x30);direct=true;}
        else if(image_word(flight,0x38)==1){
            if(flight[0x30]!=1 || flight[0x31]!=1 || s[0xe0]){if(current==0){set_mode(0x50);predict=true;direct=true;}}
            else if(current==0x50){set_mode(0);direct=true;}
        }
    }else{
        float elapsed=now-image_float(s,0x5c);unsigned type=image_word(flight,0x38);
        switch(current){
            case 0x20:if(elapsed>image_float(flight,0x24)){set_mode(ready_mode());image_float_set(s,0x5c,now);direct=true;}break;
            case 0x21:if(now-image_float(s,0x60)>settings.lock_hold){set_mode((type==2)|0x30);direct=true;}break;
            case 0x30:if((flight[0x81]?settings.additional_time:0.f)+image_float(flight,0x28)<elapsed){set_mode(context.inputcc==1?unsigned(flight[0x80])<<4:0);direct=true;}break;
            case 0x31:if(elapsed>(flight[0x81]?settings.additional_time:0.f)+image_float(flight,0x28)){set_mode(0x50);predict=true;direct=true;}break;
            default:if(ir_manager_signed(current)>0x31 && elapsed>image_float(flight,0x2c)){set_mode(context.inputcc==1?unsigned(flight[0x80])<<4:0);direct=true;}break;
        }
        if(!direct && ir_manager_signed(mode())>0 && type==1 && flight[0x30]==1 && flight[0x31]==1 && !s[0xe0])set_mode(0);
    }
    current=mode();bool acquired_from_scan=false;signed char part;__builtin_memcpy(&part,s+0x65,1);
    if(!predict && current==0x31){
        observed.tracking=false;if(seek(4,old,body,part,extra))return 2;__builtin_memcpy(s+0x65,&part,1);image_float_set(s,0x68,observed.observation.strength);
        if(observed.tracking){set_mode(0x40);acquired_from_scan=true;}else predict=true;
    }else if(current==0x50)predict=true;
    s[0x78]=s[0x110];bool publish=true;
    if(predict){
        const float* q=c.old_body+3;float z=q[0]*q[2]-q[3]*q[1];z=z+z;float y=q[2]*q[3]+q[1]*q[0];y=y+y;float x=q[3]*q[3]+q[0]*q[0];x=(x+x)+(-1.f);
        float norm=__builtin_sqrtf((z*z+y*y)+x*x),inverse=norm>4.e-19f?1.f/norm:0.f;
        float scale=(.5f*image_float(flight,0x48))*inverse,travel[3];float forward[3]={x,y,z};
        for(unsigned j=0;j<3;++j)travel[j]=(forward[j]*scale+c.old_body[7+j])*image_float(flight,0x40);
        if(flight[0x30]==1 && s[0xe0]){
            float speed=a[0x28]&1?-image_float(a,0x30):a[0x34]?image_float(a,0x38):0.f;speed=speed+image_float(flight,0x48);
            float drift=flight[0x1f8]?0.f:image_float(flight,0x1f4)*.18260720372200012f;
            float coefficient=image_float(flight,0xbc),denominator=speed*coefficient+drift;
            float lead=magnitude(denominator)>4.e-19f?(coefficient*image_float(a,0x2c))/denominator:0.f;lead=lead*speed;
            if(image_float(a,0x2c)-image_float(flight,0x44)<=lead){
                float distance=smin(image_float(a,0x2c)+speed*-3.f,lead);
                float projection=(direction[2]*travel[2]+direction[1]*travel[1])+direction[0]*travel[0];
                float required=(direction[2]*distance*direction[2]+direction[1]*distance*direction[1])+(distance*direction[0])*direction[0];
                if(projection<required)for(unsigned j=0;j<3;++j)travel[j]=direction[j]*distance;
            }else{image_float_set(s,0x68,0.f);publish=false;}
        }
        if(publish){
            float predicted_old[11],predicted_body[11];__builtin_memcpy(predicted_old,old,44);__builtin_memcpy(predicted_body,body,44);
            for(unsigned j=0;j<3;++j){predicted_old[j]=old[j]+travel[j];predicted_body[j]=travel[j]+body[j];}
            signed char temporary=-1;observed.tracking=false;if(seek(3,predicted_old,predicted_body,temporary,0))return 2;image_float_set(s,0x68,observed.observation.strength);
            if(seek(2,old,body,part,extra))return 2;__builtin_memcpy(s+0x65,&part,1);
        }
    }else{
        unsigned value=acquired_from_scan?0x30u:mode()-0x10u;value=(value<<28)|(value>>4);unsigned seeker_mode=0;
        if(value==0)seeker_mode=1;else if(value==1)seeker_mode=(settings.additional_mask!=0)&flight[0x81];else if(value==2)seeker_mode=4;else if(value==3)seeker_mode=flight[0x4d]|4;
        observed.tracking=false;if(seek(seeker_mode,old,body,part,extra))return 2;__builtin_memcpy(s+0x65,&part,1);image_float_set(s,0x68,observed.observation.strength);
        if(mode()==0x30 && observed.tracking)set_mode(0x40);else if(mode()==0x40 && !observed.tracking)set_mode((image_word(flight,0x38)==2)|0x30);
    }
    unsigned display=mode();
    if(publish){
        __builtin_memcpy(s+0x1c,s+0x84,12);__builtin_memcpy(s+0x28,s+0xa8,4);s[0x2c]=s[0xac];s[0x2d]=static_cast<unsigned char>(observed.observation.directional);s[0x2e]=optical[0x7c];
        __builtin_memcpy(s+0x30,observed.observation.auxiliary,12);__builtin_memcpy(s+0x44,s+0x68,4);s[0x42]=display==0x31 || display==0x50;s[0x48]=image_float(s,0xa4)>0.f;
        if(display==0x50 || display==0x31)display=flight[0x30]==1 && flight[0x31]==1?unsigned(s[0xe0])*0x20+0x30:0x50;
        else if(ir_manager_signed(display)>0x20 && (display==0x30 || display==0x21))display=0x30;
    }
    image_word_set(s,0x3c,display);state=work;return 0;
}
}
