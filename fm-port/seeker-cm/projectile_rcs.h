#pragma once
#include "thermal.h"
namespace wt_sensor {
// 14141c406..14141c42c after geometry-resource resolution. Geometry fields:
// 1437dbbc3 stores caliber at +0; 1437dbda8 stores length at +0x30.
// The two globals are explicit loaded inputs, never real-world constants.
// Failure means the scalar library domain is not ported; leave output intact.
inline bool projectile_body_rcs(float caliber,float length,float coefficient,
                                float exponent,bool fused,float& output){
    float power;
    if(!game_power(length+caliber,exponent,power,fused))return false;
    output=power*coefficient;
    return true;
}
}
