#pragma once
#include "countermeasure_inventory.h"
namespace wt_sensor {
// 1414665c4..1414667df inside the weapon loader 14145ed70.
// One increment per loaded ammunition entry, regardless of how many bands emit.
// Finite loaded values; XMM7 is zero from 141464e57. These are mixture weights,
// not remaining ammunition. Geometry-derived RCS is not used in this branch.
inline CountermeasureCounts classify_countermeasure(const unsigned char* signature,
                                                    CountermeasureCounts weights){
    bool ir=false,radar=false;
    for(unsigned i=0;i<10;++i){
        float emission;__builtin_memcpy(&emission,signature+0x24+28*i,4);
        ir=ir || emission>0.0f;
    }
    if(signature[0x33c]==1)for(unsigned i=0;i<18;++i){
        float multiplier;__builtin_memcpy(&multiplier,signature+0x13c+28*i,4);
        radar=radar || multiplier>0.0f;
    }
    if(ir)weights.flares=add_word(weights.flares,1);
    if(radar)weights.chaff=add_word(weights.chaff,1);
    return weights;
}
}
