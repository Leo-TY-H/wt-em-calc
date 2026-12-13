#pragma once
#include "response_math.h"
#include "weapon_random.h"
namespace wt_sensor {
// Exact freshly zeroed Rocket allocation boundary in141439a30: base
//14141d8e0 with kind3, its14141de80(nullptr) reset, class defaults and two
//helper constructors141c67480/141c67540. This is not a reused-object reset.
// Pointer identities are explicit replay keys. C++ never dispatches through
// the encoded game vtable addresses in this retained ABI image.
struct CmFreshRocketGlobals {
    unsigned long long object_key,allocator_a,allocator_b,helper_a_key,helper_b_key;
    unsigned reference_epoch;
    float atmosphere_cap,density;
    unsigned char helper_b_padding53;
};
struct CmFreshRocketImage {
    alignas(16) unsigned char body[0x808];
    unsigned char helper_a[0x18],helper_b[0x58];
};
template<class T> inline void cm_image_store(unsigned char* p,unsigned offset,const T& value){__builtin_memcpy(p+offset,&value,sizeof(value));}
template<class T> inline T cm_image_load(const unsigned char* p,unsigned offset){T value;__builtin_memcpy(&value,p+offset,sizeof(value));return value;}
inline float cm_constructor_density(float cap,float density){
    //14141df64..14141dfc5; exact current density polynomial at zero altitude.
    float low=smin(cap,0.f),high=smax(0.f,cap);
    float polynomial=fvalue(0x2087030au)*low+fvalue(0xa98367b7u);
    polynomial=polynomial*low+fvalue(0x3172a92du);
    polynomial=polynomial*low+fvalue(0xb8c932b3u);
    polynomial=polynomial*low+1.f;
    return ((cap*density)*polynomial)/high;
}
inline void cm_construct_fresh_rocket(const CmFreshRocketGlobals& globals,unsigned& shared_seed,
        CmFreshRocketImage& image){
    auto* p=image.body;__builtin_memset(p,0,sizeof(image.body));
    // Base object14141d8e0. All omitted fields are zero from the factory's
    // explicit memset0x808; nonzero stores below are final fresh-path values.
    cm_image_store(p,0,0x146d9b3c0ull);
    cm_image_store(p,0x30,globals.allocator_a);cm_image_store(p,0xd0,globals.allocator_b);
    p[0x4c]=3;cm_image_store(p,0x64,globals.reference_epoch-2u);p[0x68]=0xff;
    const unsigned negative_ones[]={0x14u,0x3ecu,0x450u,0x5f8u,0x5fcu,0x64cu,0x65cu,0x714u,0x71cu};
    for(unsigned offset:negative_ones)cm_image_store(p,offset,0xbf800000u);
    const unsigned ones[]={0x6cu,0x94u,0xe0u,0xe4u,0xe8u,0x150u,0x154u,0x164u,0x168u,0x16cu,0x170u,0x174u,0x178u,0x180u,0x184u,0x18cu,0x194u,0x1a8u,0x1acu,0x1b0u,0x1b4u,0x364u,0x3c4u,0x3fcu,0x43cu,0x44cu,0x460u,0x5d8u,0x630u};
    for(unsigned offset:ones)cm_image_store(p,offset,0x3f800000u);
    cm_image_store(p,0x17c,0x3f000000u);cm_image_store(p,0x188,0x400ccccdu);cm_image_store(p,0x190,0x3e99999au);
    const unsigned invalid_words[]={0x50u,0x3e8u,0x4a0u,0x4dcu,0x4f8u,0x4fcu,0x500u,0x504u,0x534u,0x540u,0x544u,0x548u,0x54cu,0x5c0u,0x5e0u,0x5e8u,0x5f0u,0x700u,0x720u,0x730u,0x340u};
    for(unsigned offset:invalid_words)cm_image_store(p,offset,0xffffffffu);
    const unsigned set_bytes[]={0x78u,0x80u,0xa0u,0x458u,0x5dcu};for(unsigned offset:set_bytes)p[offset]=1;
    p[0x4e0]=p[0x735]=p[0x344]=0xff;p[0x5ee]=10;
    cm_image_store(p,0x470,0x146d97528ull);cm_image_store(p,0x498,globals.object_key);
    cm_image_store(p,0x4d4,globals.reference_epoch);cm_image_store(p,0x4e4,15u);
    cm_image_store(p,0x508,0x7fffffffu);cm_image_store(p,0x50c,0x7fffffffffffffffull);
    cm_image_store(p,0x518,0xffffffffffffffffull);
    const unsigned invalid_halves[]={0x4c0u,0x514u,0x5ecu,0x5f4u};for(unsigned offset:invalid_halves)cm_image_store(p,offset,static_cast<unsigned short>(0xffff));
    // The three fresh body images use quaternion[x]=1 and time=-1. This
    // constructor convention is not replaced with the usual w=1 identity.
    float density=cm_constructor_density(globals.atmosphere_cap,globals.density);
    const unsigned bodies[]={0x1c8u,0x244u,0x2c0u};for(unsigned offset:bodies){
        cm_image_store(p,offset+12,0x3f800000u);cm_image_store(p,offset+52,0xbf800000u);cm_image_store(p,offset+92,density);
    }
    cm_image_store(p,0x348,1u);
    //14141e5c6..14141e5f0. The later successful property bind calls the reset
    //again and consumes another shared draw; this function performs only the
    //base-construction draw and never resets the incoming shared stream.
    shared_seed+=0x9e3779b9u;cm_image_store(p,0x45c,weapon_hash_word(shared_seed)>>1);
    __builtin_memset(image.helper_a,0,sizeof(image.helper_a));cm_image_store(p,0x738,globals.helper_a_key);
    //Rocket defaults inside141439a30, then141c67540 helper allocation.
    cm_image_store(p,0,0x146d9b1c0ull);cm_image_store(p,0x74c,0xffffffffu);
    cm_image_store(p,0x770,0xffffffffffffffffull);p[0x778]=1;p[0x789]=1;cm_image_store(p,0x78c,0x3f800000u);cm_image_store(p,0x7bc,0xffffffffu);
    __builtin_memset(image.helper_b,0,sizeof(image.helper_b));
    cm_image_store(image.helper_b,0x48,0x3f80000043960000ull);image.helper_b[0x53]=globals.helper_b_padding53;cm_image_store(image.helper_b,0x54,0xffffffffu);
    cm_image_store(p,0x760,globals.helper_b_key);
    p[0x148]=2; //141439d24 fresh wrapper transfers native ownership before bind.
}
}
