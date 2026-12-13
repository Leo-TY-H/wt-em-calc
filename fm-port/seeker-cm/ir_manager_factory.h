#pragma once
#include "ir_manager_prelaunch.h"
namespace wt_sensor {
struct IrManagerFlightImage {unsigned char bytes[0x268];};
struct IrManagerFactoryReferences {unsigned long long vtable,flight,optical;};
inline void ir_factory_qword(unsigned char* image,unsigned at,unsigned long long value){__builtin_memcpy(image+at,&value,8);}
//14402a7f0..14402a9bb, launcher/prelaunch allocation0x118. Preserve allocator
//bytes the constructor does not write; initialize only native fields.
inline unsigned ir_prelaunch_factory(const unsigned char* flight,unsigned flight_size,
        unsigned long long flight_reference,IrPrelaunchState& state){
    if(!flight || flight_size<0x118)return 2;IrPrelaunchState work=state;auto* s=work.bytes;
    const unsigned first[4]={0x3f800000u,0,0,0xbf800000u}; //14734c4c0
    const unsigned second[4]={0,0,0,0xffffffffu}; //1472b96d0
    __builtin_memcpy(s+0x1c,first,16);s[0x2c]=s[0x2d]=s[0x2e]=0;__builtin_memcpy(s+0x30,second,16);image_word_set(s,0x44,0);s[0x49]=0;image_word_set(s,0x4c,0xffffffffu);
    ir_factory_qword(s,0,0x146da43d0ull);ir_factory_qword(s,0x50,flight_reference);image_word_set(s,0x68,0);s[0x6c]=0;s[0x78]=1;s[0xd4]=255;
    __builtin_memset(s+0x7c,0,8);image_float_set(s,0x84,1.f);__builtin_memset(s+0x88,0,32);image_float_set(s,0xa8,-1.f);s[0xac]=0;
    __builtin_memset(s+0xb0,0,8);ir_factory_qword(s,0xb8,0xffffffff00000000ull);s[0xc0]=0;s[0xc1]=255;ir_factory_qword(s,0xc4,0xffffffff00000000ull);image_word_set(s,0xcc,0);s[0xd0]=0;s[0xd1]=1;s[0xd2]=0;
    s[0xe0]=0;__builtin_memset(s+0xe4,0,32);__builtin_memset(s+0x101,0,8);s[0x110]=1;ir_factory_qword(s,0x5c,0xff7fffffff7fffffull);s[0x64]=1;s[0x65]=255;
    unsigned type=image_word(flight,0x38),mode=type==2?0x31u:type==1?0x50u:0x30u;image_word_set(s,0x58,flight[0x3c]?mode:0);
    work.property_offset=0x88;ir_factory_qword(s,0x70,flight_reference+0x88);ir_factory_qword(s,0xd8,flight_reference+0x1f4);
    s[0x14]=flight[0x4d];image_word_set(s,0x18,image_word(flight,0x114));s[8]=1;
    float cosine=image_float(flight,0xb8),sine=__builtin_sqrtf(1.f-cosine*cosine);image_float_set(s,0x10,sine);image_float_set(s,0xc,sine);__builtin_memcpy(s+0x40,flight+0x108,2);s[0x42]=type==1;
    state=work;return 0;
}
//14402c760..14402cb59. Caller owns allocation and untouched allocator bytes.
//Pointer/reference words are explicit, so a WASM host can use stable packet
//identities without dereferencing native desktop addresses.
inline unsigned ir_manager_factory(const unsigned char* flight,unsigned flight_size,
        const unsigned char* optical,const IrPrelaunchState& prelaunch,
        const IrManagerFactoryReferences& references,IrManagerFlightImage& image){
    if(!flight || !optical || flight_size<0x258)return 2;
    IrManagerFlightImage work=image;auto* s=work.bytes;const auto* p=prelaunch.bytes;
    __builtin_memset(s+8,0,16);s[0x24]=0;__builtin_memset(s+0x28,0,16);image_float_set(s,0x2c,1.f);s[0x18]=0;__builtin_memset(s+0x1c,0,8);
    image_float_set(s,0x38,-1.f);s[0x3c]=s[0x3d]=s[0x3e]=0;__builtin_memset(s+0x40,0,12);s[0x4c]=1;s[0x4d]=0;image_word_set(s,0x50,0);s[0x54]=0;
    __builtin_memset(s+0x58,0,16);image_float_set(s,0x68,1.f);__builtin_memset(s+0x6c,0,12);image_float_set(s,0x78,-1.f);__builtin_memset(s+0x7c,0,8);
    ir_factory_qword(s,0,references.vtable);ir_factory_qword(s,0xc8,references.flight);ir_factory_qword(s,0xe0,0);s[0xe8]=1;s[0x144]=255;
    __builtin_memset(s+0xec,0,8);image_float_set(s,0xf4,1.f);__builtin_memset(s+0xf8,0,32);image_float_set(s,0x118,-1.f);s[0x11c]=0;
    __builtin_memset(s+0x120,0,8);ir_factory_qword(s,0x128,0xffffffff00000000ull);s[0x130]=0;s[0x131]=255;ir_factory_qword(s,0x134,0xffffffff00000000ull);image_word_set(s,0x13c,0);s[0x140]=0;s[0x141]=1;s[0x142]=0;
    ir_factory_qword(s,0x148,0);s[0x150]=0;__builtin_memset(s+0x154,0,32);__builtin_memset(s+0x171,0,8);s[0x1cc]=0;
    __builtin_memset(s+0x180,0,64);__builtin_memset(s+0x1d0,0,144);ir_factory_qword(s,0x260,0);
    unsigned type=image_word(flight,0x38),mode=type==1?0:type==2?(image_word(p,0x58)==0x40?4:0):4;
    image_word_set(s,0xd0,mode);image_word_set(s,0xd4,0);s[0xd8]=255;ir_factory_qword(s,0xe0,references.optical);
    __builtin_memcpy(s+0xec,p+0x7c,80);image_word_set(s,0x12c,0xffffffffu);s[0x130]=0;
    ir_factory_qword(s,0x148,references.flight+0x1f4);__builtin_memcpy(s+0x150,p+0xe0,44);
    ir_factory_qword(s,0x1d0,references.flight+0x20c);float denominator=image_float(flight,0x254),inverse=magnitude(denominator)>4.e-19f?1.f/denominator:0.f;
    for(unsigned axis=0;axis<2;++axis){unsigned at=0x180+axis*0x20;__builtin_memcpy(s+at,flight+0x244,12);__builtin_memcpy(s+at+16,flight+0x250,4);image_float_set(s,at+20,inverse);}
    ir_factory_qword(s,0x228,references.flight+0x260);ir_factory_qword(s,0x220,0);ir_factory_qword(s,0x218,references.flight+0x2f0);ir_factory_qword(s,0x260,references.flight+0x368);__builtin_memset(s+0x230,0,16);
    s[0x24]=flight[0x4d];image_word_set(s,0x28,image_word(optical,0x8c));s[0x18]=1;
    float cosine=image_float(optical,0x30),sine=__builtin_sqrtf(1.f-cosine*cosine);image_float_set(s,0x20,sine);image_float_set(s,0x1c,sine);s[0x7c]=p[0x6c];
    image=work;return 0;
}
//Shared parent virtual+8,143668160..143668168, copies the native16-byte
//activation/designation packet. No launch boolean or target point is inferred.
inline void ir_manager_set_activation(unsigned char* manager,const unsigned char* activation16){__builtin_memcpy(manager+8,activation16,16);}
}
