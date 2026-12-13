#pragma once
#include "response_math.h"
namespace wt_sensor {
inline void sensor_local_point(const float* f,const float* target,float* out){
    float a=f[0],d=f[1],g=f[2],b=f[3],e=f[4],h=f[5],c=f[6],v=f[7],i=f[8];
    float determinant=(v*b)*g+((h*d)*c+(e*a)*i);
    determinant=determinant-((g*e)*c+((v*h)*a+(b*d)*i));float inverse=1.f/determinant;
    float rows[9]={i*e-v*h,c*h-b*i,v*b-c*e,g*v-d*i,i*a-g*c,c*d-v*a,h*d-g*e,g*b-h*a,e*a-b*d};
    float dx=target[0]-f[9];
    for(unsigned n=0;n<3;++n){float r0=rows[n*3]*inverse,r1=rows[n*3+1]*inverse,r2=rows[n*3+2]*inverse;
        out[n]=(r0*dx+(r2*target[2]+r1*target[1]))-(r2*f[11]+r1*f[10]);}
}
inline float projected_extent(const float* matrix,const float* axis,const float* size){
    float a=axis[0],b=axis[1],c=axis[2];
    float values[3]={(matrix[2]*c+matrix[1]*b)+matrix[0]*a,
        (matrix[5]*c+matrix[3]*a)+matrix[4]*b,(matrix[7]*b+matrix[6]*a)+matrix[8]*c};
    float t0=magnitude(values[0]*size[0]),t1=magnitude(values[1]*size[1]),t2=magnitude(values[2]*size[2]);
    return (t1+t0)+t2;
}
inline float response_lobe(float square,const float* lobe,bool sides,bool fused){
    if(1.f-square>magnitude(lobe[0])*lobe[0])return 1.f;
    float v=response_exp(-square*lobe[1],fused);
    if(sides && v<lobe[2]){
        float angle=response_asin(smin(__builtin_sqrtf(square),1.f));
        float denominator=1.5707963705062866f-lobe[4];
        float fraction=magnitude(denominator)>4.e-19f?smax(angle-lobe[4],0.f)/denominator:0.f;
        v=smax(v,response_exp((lobe[5]*-2.f)*fraction,fused)*lobe[2]);
    }
    return v;
}
// Current 1434eea60, 192-byte packet and 64-byte output. Rejection preserves output.
// Finite inputs and nonsingular supplied frame are the native caller contract.
inline bool finite_response(const unsigned char* packet,unsigned char* output,bool fused=false){
    float p[48];__builtin_memcpy(p,packet,192);
    float x=p[30],y=p[31],z=p[32],w=p[33],cx=p[35],cy=p[36],cz=p[37];
    float zx=(z+z)*x,wy=(w+w)*y,yz=y*(z+z),wx=w*(x+x),zw=(z+z)*w,xy=(x+x)*y;
    float ww=(w*w+w*w)+-1.f,xx=(x*x+x*x)+ww,yy=(y*y+y*y)+ww,zz=(z*z+z*z)+ww;
    float target[3]={(((wy+zx)*cz+(xy-zw)*cy)+xx*cx)+p[27],
        (((yz-wx)*cz+(zw+xy)*cx)+yy*cy)+p[28],(((wx+yz)*cy+(zx-wy)*cx)+p[29])+zz*cz};
    float local[3];sensor_local_point(p,target,local);if(local[0]<0.f)return false;
    float delta[3]={target[0]-p[9],target[1]-p[10],target[2]-p[11]};
    float square=(delta[2]*delta[2]+delta[1]*delta[1])+delta[0]*delta[0];if(square<100.f)return false;
    float earth=p[26]*6371000.f,earth2=earth*earth,h1=smax(p[10],1.f)+earth,h2=smax(p[34],1.f)+earth;
    float a=h1*h1-earth2,b=h2*h2-earth2,root=__builtin_sqrtf(b*a);
    if(square>(b+a)+(root+root))return false;
    float distance=__builtin_sqrtf(square),inverse=distance>4.e-19f?1.f/distance:0.f,base=inverse*inverse;
    if((packet[0xac]&1) && distance<=p[45])base=distance>p[44]?p[47]:distance<p[44]?base*p[46]:p[46];
    if(p[41]*base<p[42])return false;
    float unit[3]={local[0]*inverse,local[1]*inverse,local[2]*inverse};float matrix[9];
    if(x==0.f && y==0.f && z==0.f && w==0.f){float identity[9]={1,0,0,0,1,0,0,0,1};__builtin_memcpy(matrix,identity,36);}
    else{
        float v[9]={2.f*(x*x+w*w)+-1.f,2.f*(y*x-z*-w),2.f*(-w*y+x*z),
            2.f*(z*-w+y*x),2.f*(y*y+w*w)+-1.f,2.f*(y*z-(-x)*w),
            2.f*(x*z-(-w)*y),2.f*((-x)*w+y*z),2.f*(z*z+w*w)+-1.f};__builtin_memcpy(matrix,v,36);
    }
    float vertical=projected_extent(matrix,p+3,p+38),horizontal=projected_extent(matrix,p+6,p+38);
    float shrink=smin(vertical,horizontal)*inverse;
    float uy=unit[1]>0.f?smax(unit[1]-shrink,0.f):smin(shrink+unit[1],0.f);
    float uz=unit[2]>0.f?smax(unit[2]-shrink,0.f):smin(shrink+unit[2],0.f);
    float y2=uy*uy,radial=((p[24]*p[24])*y2)+uz*uz;
    float gain=smin(response_lobe(radial,p+12,packet[0x64]!=0,fused),response_lobe(y2,p+18,packet[0x64]!=0,fused));
    float strength=base*gain;if(p[41]*strength<p[42])return false;
    float result[13]={delta[0]*inverse,delta[1]*inverse,delta[2]*inverse,distance,inverse,unit[0],unit[1],unit[2],
        projected_extent(matrix,p,p+38),vertical,horizontal,strength,gain};__builtin_memcpy(output,result,52);return true;
}
}
