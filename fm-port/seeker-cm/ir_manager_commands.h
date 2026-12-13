#pragma once
#include "ir_manager_prelaunch.h"
namespace wt_sensor {
struct IrPrelaunchCommandSettings {unsigned additional_mask,warmup_activation;float lock_hold;IrWorldAimServices aim;};
//Native command callback14402add0..14402afde. Input key/event mapping belongs
//to the launcher; this API exposes the exact callback without inventing a mode.
inline unsigned ir_prelaunch_request(const unsigned char* flight,const unsigned char* optical,
        IrPrelaunchState& state,const IrPrelaunchContext& context,const IrPrelaunchCommandSettings& settings){
    if(!flight || !optical)return 2;IrPrelaunchState work=state;auto* s=work.bytes;unsigned mode=image_word(s,0x58);
    auto warm=[&](){image_word_set(s,0x58,0x20);image_float_set(s,0x5c,context.flight.body[13]);s[0x110]=flight[0x81]?static_cast<unsigned char>(settings.warmup_activation):1;};
    if(mode==0){
        if(!flight[0x3c]){if(context.inputcc==1 && flight[0x80]==1)image_word_set(s,0x58,0x10);else warm();}
        state=work;return 0;
    }
    if(mode==0x10){warm();state=work;return 0;}
    if(mode==0x20){if(!s[0x110] && flight[0x80]==1)s[0x110]=1;state=work;return 0;}
    if(mode==0x30 || mode==0x31){
        if(!s[0x110] && flight[0x80]==1){s[0x110]=1;state=work;return 0;}
        if(image_word(flight,0x38)==2 && !flight[0x3c]){warm();state=work;return 0;}
    }else if(mode==0x50 && image_word(flight,0x38)==2 && !flight[0x3c]){warm();state=work;return 0;}
    unsigned short allowed;__builtin_memcpy(&allowed,optical+0x7e,2);unsigned mask=unsigned(allowed)|(flight[0x81]?settings.additional_mask:0);
    IrWorldAim aim{};aim.bytes[0]=255;
    if(ir_world_select_aim(context.flight.body,context.flight.designations,context.flight.designation_count,mask,mask,aim,settings.aim))return 2;
    unsigned type_bit=1u<<(aim.bytes[0]&31);unsigned short lock;__builtin_memcpy(&lock,optical+0x80,2);
    if(settings.lock_hold>0.f && mode==0x40 && flight[0x4d]==1 && image_float(flight,0x28)>settings.lock_hold && !(type_bit&lock)){
        image_word_set(s,0x58,0x21);image_float_set(s,0x60,context.flight.body[13]);
    }else if(flight[0x3c]){
        unsigned type=image_word(flight,0x38);image_word_set(s,0x58,type==2?0x31:type==1?0x50:0x30);
    }else image_word_set(s,0x58,context.inputcc==1 && flight[0x80]==1?unsigned(context.inputcd)<<4:0);
    state=work;return 0;
}
//Native boolean command callback14402b030..14402b449. The supplied raw body
//has14 floats, matching the native argument. Ordinary IR has surfaceAsTarget0;
//a reached surface-target branch remains explicit dependency2.
inline unsigned ir_prelaunch_set_enabled(const unsigned char* flight,const unsigned char* optical,
        IrPrelaunchState& state,bool enabled,const float* body,const IrWorldDesignation* records,unsigned count,
        const IrPrelaunchCommandSettings& settings){
    if(!flight || !optical || !body)return 2;IrPrelaunchState work=state;auto* s=work.bytes;
    if(flight[0x3c]==1){unsigned type=image_word(flight,0x38);image_word_set(s,0x58,type==2?0x31:type==1?0x50:0x30);state=work;return 0;}
    if(!enabled){image_word_set(s,0x58,0);state=work;return 0;}
    unsigned short allowed;__builtin_memcpy(&allowed,optical+0x7e,2);unsigned mask=unsigned(allowed)|(flight[0x81]?settings.additional_mask:0);IrWorldAim aim{};aim.bytes[0]=255;
    if(ir_world_select_aim(body,records,count,mask,mask,aim,settings.aim))return 2;
    float world_direction[3],world_rate[3],direction[3],rate[3];__builtin_memcpy(world_direction,aim.bytes+0x10,12);__builtin_memcpy(world_rate,aim.bytes+0x1c,12);
    mode_body_direction(body+3,world_direction,direction);mode_body_direction(body+3,world_rate,rate);
    image_float_set(s,0x9c,image_float(optical,0x34));image_float_set(s,0xa0,image_float(optical,0x34));
    SharedProperties properties;__builtin_memcpy(&properties,optical+0x84,36);SharedState shared;__builtin_memcpy(&shared,s+0x7c,32);
    bool accepted=shared_designate(properties,body+3,direction,rate,shared,true);__builtin_memcpy(s+0x7c,&shared,32);
    if(accepted){if(optical[0x54]==1 && s[0x78])return 2;s[0xac]=0;__builtin_memset(s+0xb0,0,12);}
    else s[0xac]=0;
    s[0xd0]=0;image_word_set(s,0x58,0x20);image_float_set(s,0x5c,body[13]);state=work;return 0;
}
}
