#pragma once
#include "response_math.h"
#include "optical_band.h"
#include "atan_table.h"
namespace wt_sensor {
// 146c6f868, finite float32 arguments, double intermediates, nearest rounding.
inline float game_atan2(float y,float x){
    bool nx=(fbits(x)>>31)!=0,ny=(fbits(y)>>31)!=0;double ax=magnitude(x),ay=magnitude(y);
    constexpr double pi=3.141592653589793,half_pi=1.5707963267948966;
    auto signed_value=[&](float v){return fvalue(fbits(v)|(ny?0x80000000u:0));};
    if(ay==0.)return nx?signed_value(float(pi)):y;
    if(ax==0.)return signed_value(float(half_pi));
    int delta=int((dbits(ay)>>52)&2047)-int((dbits(ax)>>52)&2047);
    if(delta>26)return signed_value(float(half_pi));
    if(delta< -13 && !nx)return float(double(y)/double(x));
    if(delta< -26 && nx)return signed_value(float(pi));
    bool swapped=ay>ax;if(swapped){double t=ay;ay=ax;ax=t;}
    double ratio=ay/ax,angle;
    if(ratio>.0625){
        int index=int(ratio*256.+.5);
        double residual=(ay*256.-double(index)*ax)/(double(index)*ay+ax*256.);
        angle=residual+atan_table[index-16];angle-=((residual*residual)*residual)*.33333333333224097;
    }else if(ratio>=.0001){
        double squared=ratio*ratio,coefficient=.19999999999393223-squared*.1428571356180717;
        coefficient=.3333333333333317-coefficient*squared;angle=ratio-coefficient*(squared*ratio);
    }else angle=ratio;
    if(swapped)angle=half_pi-angle;if(nx)angle=pi-angle;if(ny)angle=-angle;return float(angle);
}
struct SharedProperties {float angle_max,cosine_square,lock_max,park[2],rate_max,alpha,beta,gate_rate;};
struct SharedState {float angles[2],direction[3],rate[3];};
inline void cross3(const float* a,const float* b,float* c){c[0]=a[1]*b[2]-a[2]*b[1];c[1]=a[2]*b[0]-a[0]*b[2];c[2]=a[0]*b[1]-a[1]*b[0];}
inline void normalize3(float* v,unsigned phase){
    float x=v[0]*v[0],y=v[1]*v[1],z=v[2]*v[2];
    float squared=phase==0?(z+y)+x:phase==1?z+(y+x):(z+x)+y;
    float length=__builtin_sqrtf(squared);
    if(phase==2 && length<=1.e-9f){v[0]=1.f;v[1]=0.f;v[2]=0.f;return;}
    float inverse=length>4.e-19f?1.f/length:0.f;for(unsigned i=0;i<3;++i)v[i]=v[i]*inverse;
}
inline void shared_coast_body(const float* q,const float* u,float* out){
    float x=q[0],y=q[1],z=q[2],w=q[3];
    float a=x*(z+z),b=(z+z)*y,nw=-2.f*w,d=y*nw,e=x*nw,c=nw*z,f=(x+x)*y;
    float ww=(w*w+w*w)-1.f,xx=(x*x+x*x)+ww,yy=(y*y+y*y)+ww,zz=(z*z+z*z)+ww;
    // Current compiler order at 1434f23e2..23e7, 2425..242a, 2451..2456.
    out[0]=((d+a)*u[2]+(f-c)*u[1])+xx*u[0];
    out[1]=((b-e)*u[2]+yy*u[1])+(f+c)*u[0];
    out[2]=(zz*u[2]+(e+b)*u[1])+(a-d)*u[0];
}
inline void shared_world_residual(const float* q,const float* m,const float* predicted,float* out){
    float x=q[0],y=q[1],z=q[2],w=q[3];float a=(z+z)*x,b=y*(z+z),c=(z+z)*w,d=(w+w)*y,e=w*(x+x),f=(x+x)*y;
    float ww=(w*w+w*w)-1.f,xx=(x*x+x*x)+ww,yy=(y*y+y*y)+ww,zz=(z*z+z*z)+ww;
    out[0]=(((d+a)*m[2]+(f-c)*m[1])-predicted[0])+xx*m[0];
    out[1]=(((b-e)*m[2]+(c+f)*m[0])-predicted[1])+yy*m[1];
    out[2]=(((e+b)*m[1]+(a-d)*m[0])-predicted[2])+zz*m[2];
}
inline void shared_slew(const SharedProperties& p,const float* desired,float* angles,float dt,bool lock_limit,bool authored){
    float targets[2]={game_atan2(-desired[2],desired[0]),game_atan2(desired[1],__builtin_sqrtf(desired[2]*desired[2]+desired[0]*desired[0]))};
    float step=(authored?p.rate_max:10.f)*dt,limit=lock_limit?p.lock_max:p.angle_max;
    for(unsigned i=0;i<2;++i){float change=smin(step,smax(-step,targets[i]-angles[i]));change=smin(limit-angles[i],smax(-limit-angles[i],change));angles[i]=change+angles[i];}
}
// Complete numerical state updates of 1434f1c60 (measurement) and 1434f2210 (coast).
// The parent owns observation availability and lock history. dt must be positive.
inline void shared_update_state(const SharedProperties& p,const float* q,const float* measurement,SharedState& state,
                          float dt,bool lock_limit,bool authored,bool coast,bool* measurement_accepted){
    float turn[3],predicted[3];cross3(state.direction,state.rate,turn);
    for(unsigned i=0;i<3;++i)predicted[i]=turn[i]*dt+state.direction[i];normalize3(predicted,coast?2:0);
    float desired[3];if(coast)shared_coast_body(q,predicted,desired);else copy3(desired,measurement);
    shared_slew(p,desired,state.angles,dt,lock_limit,authored);
    if(coast){copy3(state.direction,predicted);return;}
    float residual[3],error[3];shared_world_residual(q,desired,predicted,residual);cross3(residual,predicted,error);
    float gate=p.gate_rate*dt;bool accepted=true;for(unsigned i=0;i<3;++i)if(magnitude(error[i])>gate)accepted=false;
    if(measurement_accepted)*measurement_accepted=accepted;
    copy3(state.direction,predicted);
    if(accepted){
        float step=(authored?p.rate_max:10.f)*dt;for(unsigned i=0;i<3;++i)error[i]=smin(step,smax(-step,error[i]));
        cross3(predicted,error,turn);for(unsigned i=0;i<3;++i)state.direction[i]=turn[i]*p.alpha+predicted[i];normalize3(state.direction,1);
        float gain=p.beta/dt;for(unsigned i=0;i<3;++i)state.rate[i]=smin(10.f,smax(-10.f,error[i]*gain+state.rate[i]));
    }
}
// Preserve the original state-only interface. Coast has no exposed acceptance
// result; the separate measurement entry returns native 1434f1c60's AL value.
inline void shared_update(const SharedProperties& p,const float* q,const float* measurement,SharedState& state,
                          float dt,bool lock_limit,bool authored,bool coast){
    shared_update_state(p,q,measurement,state,dt,lock_limit,authored,coast,nullptr);
}
inline bool shared_measure(const SharedProperties& p,const float* q,const float* measurement,SharedState& state,
                           float dt,bool lock_limit,bool authored){
    bool accepted=false;
    shared_update_state(p,q,measurement,state,dt,lock_limit,authored,false,&accepted);
    return accepted;
}
}
