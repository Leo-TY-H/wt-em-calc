#pragma once
#include "seeker_filter.h"
namespace wt_sensor {
inline void head_half_trig(float angle,float& sine,float& cosine){
    float scaled=angle*.9999999403953552f,half=scaled*.5f;
    float bias=fvalue((fbits(half)&0x80000000u)|0x3f000000u);
    float quadrant_input=scaled*.31830987334251404f+bias;
    int quadrant=int(quadrant_input);float r=float(quadrant)*-1.5707963705062866f+half,square=r*r;
    cosine=((-.0013602249091491103f*square+.04165669530630112f)*square+-.4999990165233612f)*square+1.f;
    sine=((-.0001950727018993348f*square+.00833207555115223f)*square+-.16666652262210846f)*(square*r)+r;
    if(quadrant&1){float t=sine;sine=cosine;cosine=t;}
    if(quadrant&2)sine=-sine;if((quadrant+1)&2)cosine=-cosine;
}
// Complete 1434f00b0, ordinary head-angle range and finite native quaternion.
inline void optical_boresight(const float* q,const float* angles,float* out){
    float sy,sp,cy,cp;head_half_trig(angles[0],sy,cy);head_half_trig(angles[1],sp,cp);
    float a=sy*sp,b=sy*cp,c=cy*sp,d=cy*cp;
    float z=a*c-d*b;z=z+z;float y=c*d+b*a;y=y+y;float x=d*d+a*a;x=(x+x)-1.f;
    float v[3]={x,y,z};normalize3(v,0);
    x=q[0];y=q[1];z=q[2];float w=q[3];a=(z+z)*x;b=y*(z+z);c=(z+z)*w;d=(w+w)*y;float e=w*(x+x),f=(x+x)*y;
    float ww=(w*w+w*w)-1.f,xx=(x*x+x*x)+ww,yy=(y*y+y*y)+ww,zz=(z*z+z*z)+ww;
    out[0]=((d+a)*v[2]+(f-c)*v[1])+xx*v[0];
    out[1]=((b-e)*v[2]+yy*v[1])+(c+f)*v[0];
    out[2]=(zz*v[2]+(e+b)*v[1])+(a-d)*v[0];
}
// Observer 14414c470 prefix, axes relative to the game world-up direction.
inline void optical_frame(const float* q,const float* angles,const float* origin,float* frame){
    optical_boresight(q,angles,frame);float x=frame[0],y=frame[1],z=frame[2];
    float length=__builtin_sqrtf(x*x+z*z),rx=0.f,rz=1.f;
    if(length>1.e-9f){float inverse=1.f/length;rx=(-z)*inverse;rz=inverse*x;}
    frame[3]=(-y)*rz;frame[4]=x*rz-z*rx;frame[5]=rx*y;
    frame[6]=rx;frame[7]=0.f;frame[8]=rz;copy3(frame+9,origin);
}
}
