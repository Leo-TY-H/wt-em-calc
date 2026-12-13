#pragma once
#include "optical_frame.h"
namespace wt_sensor {
// The two designation routines share this exact rotation arithmetic. It differs
// in association from the filter's residual and the frame's boresight rotation.
inline void designation_world(const float* q,const float* u,float* out){
    float x=q[0],y=q[1],z=q[2],w=q[3];
    float a=(z+z)*x,b=y*(z+z),c=(z+z)*w,d=(w+w)*y,e=w*(x+x),f=(x+x)*y;
    float ww=(w*w+w*w)+(-1.f),xx=(x*x+x*x)+ww,yy=(y*y+y*y)+ww,zz=(z*z+z*z)+ww;
    out[2]=zz*u[2]+((e+b)*u[1]+(a-d)*u[0]);
    out[1]=((b-e)*u[2]+(c+f)*u[0])+yy*u[1];
    out[0]=((d+a)*u[2]+(f-c)*u[1])+xx*u[0];
}
inline void designation_angles(const float* direction,float* angles){
    angles[1]=game_atan2(direction[1],__builtin_sqrtf(direction[2]*direction[2]+direction[0]*direction[0]));
    angles[0]=game_atan2(-direction[2],direction[0]);
}
inline void designation_rate(const float* q,const float* rate,float* out){
    designation_world(q,rate,out);for(unsigned j=0;j<3;++j)out[j]=smin(smax(out[j],-10.f),10.f);
}
// 1434f14b0..1434f1761. previous_lock_check selects whether acceptance uses the
// old head angles or the requested angles. Strictly inside both lock limits.
inline bool shared_designate(const SharedProperties& p,const float* q,const float* direction,
                             const float* rate,SharedState& s,bool previous_lock_check){
    float angles[2];designation_angles(direction,angles);const float* check=previous_lock_check?s.angles:angles;
    bool accepted=magnitude(check[0])<p.lock_max && magnitude(check[1])<p.lock_max;
    s.angles[0]=smin(smax(angles[0],-p.lock_max),p.lock_max);
    s.angles[1]=smin(smax(-p.lock_max,angles[1]),p.lock_max);
    optical_boresight(q,s.angles,s.direction);designation_rate(q,rate,s.rate);return accepted;
}
// 1434f1770..1434f1add. The reseed uses the supplied direction for the world
// state even when its computed head angles are clamped. Do not replace it by a
// boresight or normalize it: those are different native operations.
inline void shared_reseed(const SharedProperties& p,const float* q,const float* direction,
                          const float* rate,SharedState& s){
    float angles[2];designation_angles(direction,angles);
    s.angles[0]=smin(smax(angles[0],-p.lock_max),p.lock_max);
    s.angles[1]=smin(smax(-p.lock_max,angles[1]),p.lock_max);
    designation_world(q,direction,s.direction);designation_rate(q,rate,s.rate);
}
}
