#pragma once
#include "cm_factory_image.h"
namespace wt_sensor {
struct CmRecordPose {float position[3],quaternion[4],time;};
struct CmRecordSurface {float height,offset478;unsigned char flag;};
inline int cm_record_cvtt(float value){
    if(value>=-2147483648.f && value<2147483648.f)return int(value);
    return (-2147483647-1);
}
inline CmRecordPose cm_record_original_pose(const unsigned char* record){
    CmRecordPose pose;__builtin_memcpy(pose.position,record+0x14,12);__builtin_memcpy(pose.quaternion,record+0x20,16);
    pose.time=cm_image_load<float>(record,0x4c);return pose;
}
//141438951..141438c06 physical-record initialization. The selected pose is
//either the launch record or the preceding native attachment correction.
//Terrain service140fba740 queries the ORIGINAL record position even when that
//correction replaces the body position. Preserve this distinction.
inline void cm_record_body(unsigned char* body,const unsigned char* record,const CmRecordPose& pose,
        const CmRecordSurface& surface,unsigned char flag295,float parameter5,float atmosphere_cap,float density_scale){
    __builtin_memcpy(body+0x244,pose.position,12);__builtin_memcpy(body+0x250,pose.quaternion,16);
    __builtin_memcpy(body+0x260,record+0x30,12);__builtin_memcpy(body+0x26c,record+0x3c,12);cm_image_store(body,0x278,pose.time);
    __builtin_memset(body+0x284,0,16);body[0x294]=surface.flag;body[0x295]=flag295;cm_image_store(body,0x298,0ull);
    float height=.5f*pose.position[1],low=smin(height,atmosphere_cap),high=smax(height,atmosphere_cap);
    float polynomial=fvalue(0x2087030au)*low+fvalue(0xa98367b7u);
    polynomial=polynomial*low+fvalue(0x3172a92du);polynomial=polynomial*low+fvalue(0xb8c932b3u);polynomial=polynomial*low+1.f;
    cm_image_store(body,0x2a0,((atmosphere_cap*density_scale)*polynomial)/high);
    unsigned seed=(unsigned(cm_record_cvtt(pose.position[2]*100.f))^unsigned(cm_record_cvtt(pose.position[1]*100.f))^unsigned(cm_record_cvtt(pose.position[0]*100.f)))+0x9e3779b9u;
    cm_image_store(body,0x27c,seed);unsigned long long product=static_cast<unsigned long long>((seed>>16)^seed)*0x21f0aaadull;
    unsigned mixed=unsigned(product)^unsigned(product>>32);float random=fvalue((mixed>>9)|0x3f800000u)+(-1.f);cm_image_store(body,0x280,random);
    cm_image_store(body,0x2a4,(surface.height+surface.offset478)-cm_image_load<float>(record,0x18));
    cm_image_store(body,0x2a8,parameter5);cm_image_store(body,0x2ac,cm_image_load<unsigned>(record,0xdc));
    cm_image_store(body,0x2b0,0ull);cm_image_store(body,0x2b5,0ull);
    //All124 bytes copy, including the native fields the initializer leaves
    //untouched. Fresh construction supplies those bytes before this function.
    __builtin_memcpy(body+0x1c8,body+0x244,124);__builtin_memcpy(body+0x2c0,body+0x244,124);
    cm_image_store(body,0x33c,0xbf800000u);body[0xb4]=surface.flag;
    __builtin_memcpy(body+0x354,record+0x54,12);cm_image_store(body,0x36c,parameter5);
    __builtin_memcpy(body+0x360,record+0x60,12);cm_image_store(body,0x350,cm_image_load<unsigned>(record,0x50));
    body[0x468]=record[0xd8];cm_image_store(body,0x460,cm_image_load<unsigned>(record,0x70));body[0x469]=record[0xe0];body[0x46a]=record[0xd9];
}
struct CmRecordOwner {
    unsigned entity88,flags90,flags94,field3258;unsigned char flag60,flag58,component_flags1d8;
    bool component_f98_present;unsigned short kind8c;
};
inline unsigned char cm_record_flag295(const CmRecordOwner* owner,const unsigned char* record){
    if(!owner || record[0x49])return 1;
    if(!(owner->flags90&0x100u))return owner->component_f98_present && !(owner->component_flags1d8&0x80u);
    if((owner->flags94&0x8001u)==0x8001u)return owner->field3258==0;
    return 1;
}
//Fresh non-aliased wrapper path of141437c10. Selected channels and conditional
//presentation callbacks remain explicit; body math above never substitutes an
//invented surface or attachment result. Services bind existing factory modules.
template<class Services> inline bool cm_record_setup(unsigned char* body,const unsigned char* record,
        const CmRecordOwner* owner,bool gun_present,unsigned short gun_kind18,unsigned gun_index10,unsigned gun_id5c,
        unsigned char parameter6,float parameter5,bool correct_attachment,float atmosphere_cap,float density_scale,Services& services){
    if(!body || !record)return false;
    unsigned token=gun_present?(unsigned(gun_kind18)|(gun_index10<<16)):cm_image_load<unsigned>(record,0x10);
    cm_image_store(body,0x730,token);
    if(owner){body[0x46b]=parameter6|record[0xd8];body[0x10]=owner->flag60;cm_image_store(body,0x60,owner->entity88);
        if(!services.assign_owner_14023b4a0(body,*owner))return false;
    }
    body[0xa0]=record[0x48];CmRecordPose pose=cm_record_original_pose(record);
    if(correct_attachment && gun_present && owner && (owner->flags94&0x8001u)==0x8001u)
        if(!services.correct_attachment_141437c10(*owner,record,pose))return false;
    CmRecordSurface surface{};
    if(!services.surface_140fba740(record+0x14,surface))return false;
    cm_record_body(body,record,pose,surface,cm_record_flag295(owner,record),parameter5,atmosphere_cap,density_scale);
    cm_image_store(body,0x4b8,gun_present?gun_id5c:0xffffffffu);
    //Current CM definitions have no guidance block. Resolve the actual chosen
    //property/group anyway; absence must come from that record, not a default.
    unsigned long long guidance=0;
    if(!record[0xd9] && !services.selected_guidance_141437c10(record,gun_present,guidance))return false;
    if(!services.owner_physics_14142ea50(body,pose.time,guidance,record+0xb8))return false;
    if(owner && gun_present && (record[0xd9]^1u))if(!services.launcher_notification_141437c10(body,*owner,gun_index10))return false;
    cm_image_store(body,0x45c,cm_image_load<unsigned>(record,0xc));
    if(body[0x148]!=4){
        if(!services.setup_141416040(body) || !services.catchup_141424cf0(body))return false;
    }
    return services.presentation_epilogue_141437c10(body,owner);
}
}
