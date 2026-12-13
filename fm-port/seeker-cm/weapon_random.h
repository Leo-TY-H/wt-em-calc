#pragma once
#include "countermeasure_weapon.h"
namespace wt_sensor {
inline u32 weapon_hash_word(u32 value){
    u32 mixed=value^(value>>16);
    unsigned long long product=static_cast<unsigned long long>(mixed)*0x21f0aaadu;
    return u32(product)^u32(product>>32);
}
struct WeaponStepRandom {u32 seed;float gate_sample;bool gate;};
// Aircraft update 140e48056..140e4817f. The weapon index is its position in
// owner+10c0 -> array+308, not the weapon's identifier used by shot timing.
// FM+4ea8 supplies native_step. The caller recreates the local seed each update
// and weapon; mutations made by one weapon do not seed the next weapon.
inline WeaponStepRandom aircraft_weapon_random(float now,float native_step,u32 unit_id,
                                               u32 weapon_array_index,float field1030){
    u32 bucket=weapon_time_bucket(double(now)/double(native_step))+1u;
    u32 base=((unit_id&0x7ffu)+1u)*bucket+weapon_array_index*0x3c6ef372u;
    u32 seed=weapon_hash_word(base+0x9f6c7f32u)>>1;
    u32 bits=0x3f800000u|(weapon_hash_word(base+0x3da3f8ebu)>>9);
    float sample;__builtin_memcpy(&sample,&bits,4);sample=sample+-1.f;
    return {seed,sample,sample<field1030};
}
}
