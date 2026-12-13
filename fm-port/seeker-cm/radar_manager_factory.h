#pragma once
#include "radar_manager_parent.h"
#include "seeker_random.h"
namespace wt_sensor {
struct RadarPrelaunchImage {unsigned char bytes[0x100];};
struct RadarFlightImage {unsigned char bytes[0x260];};
inline void radar_factory_reference(unsigned char* p,unsigned at,unsigned long long value){__builtin_memcpy(p+at,&value,8);}
//145521420..1455215e2. Allocation is caller-owned; constructor padding and
//untouched words remain exactly as supplied by the allocator image.
inline bool radar_prelaunch_factory(const unsigned char* flight,unsigned bytes,unsigned long long identity,RadarPrelaunchImage& image){
    if(!flight || bytes<0x488)return false;auto work=image;auto* s=work.bytes;
    s[0x14]=0;const unsigned initial[4]={0,0x3f800000u,0,0};__builtin_memcpy(s+0x18,initial,16);
    s[8]=0;__builtin_memset(s+0xc,0,8);image_word_set(s,0x28,0xbf800000u);s[0x2c]=s[0x2d]=s[0x2e]=0;
    __builtin_memset(s+0x30,0,8);radar_factory_reference(s,0x38,0xffffffff00000000ull);s[0x42]=0;image_word_set(s,0x44,0);s[0x40]=s[0x41]=s[0x49]=0;image_word_set(s,0x4c,0xffffffffu);
    radar_factory_reference(s,0,0x146da4650ull);image_word_set(s,0x58,0);s[0x5c]=0;radar_factory_reference(s,0xc0,0);radar_factory_reference(s,0x68,0);image_word_set(s,0x70,0x3f800000u);
    __builtin_memset(s+0x9c,0,8);__builtin_memset(s+0x90,0,8);s[0x98]=0;__builtin_memset(s+0x74,0,16);__builtin_memset(s+0x7e,0,16);
    radar_factory_reference(s,0xa4,0xffffffffull);image_word_set(s,0xac,0xffffffffu);radar_factory_reference(s,0xb0,0xbf800000ull);s[0xb8]=0;s[0xb9]=1;image_word_set(s,0xbc,0x3f800000u);
    s[0xd0]=0;__builtin_memset(s+0xd4,0,32);__builtin_memset(s+0xf1,0,8);radar_factory_reference(s,0x60,identity);
    image_word_set(s,0x50,flight[0x2f]?unsigned(flight[0x2e])*32u+48u:0);image_word_set(s,0x54,0xff7fffffu);
    radar_factory_reference(s,0xc0,identity+0x80);radar_factory_reference(s,0xc8,identity+0x488);s[0x14]=1;image_word_set(s,0x18,image_word(flight,0x464));s[8]=1;
    image_word_set(s,0xc,image_word(flight,0x90) && flight[0x458]?image_word(flight,0xf4):0x3c8efa35u);s[0x42]=1;image=work;return true;
}
//145523240..1455235e3. Retain native partial state inheritance: seeker bytes
//68..b3 becomee0..12b; the remaining seeker flags retain constructor defaults.
inline bool radar_flight_factory(const unsigned char* flight,unsigned bytes,unsigned long long identity,
        const RadarPrelaunchImage& prelaunch,RadarFlightImage& image){
    if(!flight || bytes<0x5f8)return false;auto work=image;auto* s=work.bytes;const auto* p=prelaunch.bytes;
    __builtin_memset(s+8,0,16);s[0x24]=0;const unsigned initial[4]={0,0x3f800000u,0,0};__builtin_memcpy(s+0x28,initial,16);s[0x18]=0;__builtin_memset(s+0x1c,0,8);
    image_word_set(s,0x38,0xbf800000u);s[0x3c]=s[0x3d]=s[0x3e]=0;__builtin_memset(s+0x40,0,12);s[0x4c]=1;s[0x4d]=0;image_word_set(s,0x50,0);s[0x54]=0;
    __builtin_memset(s+0x58,0,16);image_word_set(s,0x68,0x3f800000u);__builtin_memset(s+0x6c,0,12);image_word_set(s,0x78,0xbf800000u);__builtin_memset(s+0x7c,0,8);
    radar_factory_reference(s,0,0x146d9a118ull);radar_factory_reference(s,0xc8,identity);image_word_set(s,0xd0,0);
    radar_factory_reference(s,0xe0,0);image_word_set(s,0xe8,0x3f800000u);__builtin_memset(s+0x114,0,8);__builtin_memset(s+0x108,0,8);s[0x110]=0;__builtin_memset(s+0xec,0,16);__builtin_memset(s+0xf6,0,16);
    radar_factory_reference(s,0x11c,0xffffffffull);image_word_set(s,0x124,0xffffffffu);radar_factory_reference(s,0x128,0xbf800000ull);s[0x130]=0;s[0x131]=1;image_word_set(s,0x134,0x3f800000u);
    radar_factory_reference(s,0x140,0);s[0x148]=0;__builtin_memset(s+0x14c,0,32);__builtin_memset(s+0x169,0,8);s[0x1c4]=0;__builtin_memset(s+0x178,0,64);__builtin_memset(s+0x1c8,0,144);radar_factory_reference(s,0x258,0);
    image_word_set(s,0xd4,(unsigned(flight[0x2e])^1u)*3u);image_word_set(s,0xd8,0);radar_factory_reference(s,0x138,identity+0x80);__builtin_memcpy(s+0xe0,p+0x68,76);
    radar_factory_reference(s,0x140,identity+0x488);__builtin_memcpy(s+0x148,p+0xd0,44);radar_factory_reference(s,0x1c8,identity+0x4a0);
    float divisor=image_float(flight,0x4e8),inverse=magnitude(divisor)>4.e-19f?1.f/divisor:0.f; //1472a9270
    for(unsigned j=0;j<2;++j){unsigned at=0x178+j*0x20;__builtin_memcpy(s+at,flight+0x4d8,12);image_word_set(s,at+16,image_word(flight,0x4e4));image_float_set(s,at+20,inverse);}
    radar_factory_reference(s,0x220,identity+0x4f0);radar_factory_reference(s,0x218,0);radar_factory_reference(s,0x210,identity+0x580);radar_factory_reference(s,0x258,identity+0x5f8);__builtin_memset(s+0x228,0,16);
    s[0x24]=1;image_word_set(s,0x28,image_word(flight,0x464));s[0x18]=1;image_word_set(s,0x1c,0x3c8efa35u);s[0x54]=0;s[0x7c]=p[0x5c];image=work;return true;
}
inline void radar_factory_parent(const RadarFlightImage& image,RadarManagerState& parent){__builtin_memcpy(parent.bytes,image.bytes,sizeof(parent.bytes));}
struct RadarLaunchServices {void* context;unsigned (*assign_source_channel)(void*,unsigned char,bool);};
//145524af0..145524c1f. Exactly one caller-owned RNG draw; the high byte of
//the native unsigned64-bit xor-fold becomes parent+d0. No private stream.
inline unsigned radar_manager_launch(const unsigned char* flight,unsigned bytes,RadarFlightImage& image,
        unsigned& seed,const RadarLaunchServices& services){
    if(!flight || bytes<0x578)return 2;auto work=image;auto* s=work.bytes;unsigned next=seed;
    image_word_set(s,0xd0,seeker_random_word(next)>>24);image_word_set(s,0x184,0);__builtin_memset(s+0x190,0,8);image_word_set(s,0x1a4,0);__builtin_memset(s+0x1b0,0,8);s[0x1c4]=1;
    const auto* guidance=flight+0x4f0;image_word_set(s,0x21c,guidance[0x4c]==1?2:guidance[0x2c]==1?1:0);
    image_word_set(s,0x218,!(image_float(guidance,0x84)<=0.f)); //UCOMISS zero,value;SETB includes unordered.
    image_word_set(s,0x1dc,0);__builtin_memset(s+0x1e8,0,8);image_word_set(s,0x1fc,0);__builtin_memset(s+0x208,0,8);
    if(flight[0x2e]==1){unsigned char tag=s[0x170];
        if(!services.assign_source_channel || services.assign_source_channel(services.context,tag,flight[0x84]!=0))return 2;
        s[0x7d]=1;s[0x7e]=tag;s[0x7f]=flight[0x84];
    }
    image=work;seed=next;return 0;
}
}
