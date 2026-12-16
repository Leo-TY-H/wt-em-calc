#pragma once
// Library services of the lowered gun and decoy routines, shared by the check program and
// the core. The math is the checked ports of the game's own library routines; `fused`
// selects the branch the library takes on a processor with FMA (147b672f8).
#include "gun_machine.h"
#include "../release_math.h"
#include "../cm_attachment_math.h"
#include "../ir_world_shell_pose.h"
#include "../radar_support_math.h"
#include "../seeker_filter.h"
namespace wt_sensor { namespace gun_lift {
inline bool math_service(Machine& m,U64 target,bool fused,bool& known){
    float v=m.x[0].f(0),w=m.x[1].f(0),r=0.f;bool ok=true;known=true;
    switch(target){
    case 0x146c6fc60ull:ok=release_sine(v,fused,r);break;
    case 0x146c70360ull:ok=cm_attachment_cosine(v,fused,r);break;
    case 0x146c714f4ull:ok=ir_shell_acos(v,r);break;
    case 0x146c70c90ull:r=response_asin(v);break;
    case 0x146c2f9a0ull:r=response_exp(v,fused);break;
    case 0x146c6e9a0ull:if(v==0.f && w>0.f)r=0.f;else ok=game_power(v,w,r,fused);break;
    case 0x146c6f868ull:r=game_atan2(v,w);break;
    case 0x146c70a4cull:ok=radar_fmod(v,w,r);break;
    default:known=false;return true;
    }
    if(!ok){m.failed=true;return false;}
    m.x[0]=Vector{};m.x[0].f(0,r);m.g[0]=0;return true;
}
} }
