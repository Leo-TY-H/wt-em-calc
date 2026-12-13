#pragma once
namespace wt_sensor {
// Weapon mount loader 1414b0216..1414b0465 plus 1414aff79..1414affaf.
// Current CM mounts have no parentNode/emitterOffset/turret overrides. Offset
// is explicit for the loader's ordinary absent-parent branch. A failed native
// lookup retains the identity basis established at 1414afc05..1414afc73.
inline void loaded_emitter_frame(const float* matrix,const float* offset,bool found,float* out){
    if(!found){
        for(unsigned i=0;i<12;++i)out[i]=0.f;
        out[0]=out[4]=out[8]=1.f;
        for(unsigned i=0;i<3;++i)out[9+i]=0.f+offset[i];
        return;
    }
    float ax=matrix[0],ay=matrix[1],az=matrix[2],bx=matrix[4],by=matrix[5],bz=matrix[6];
    float z[3]={bz*ay-by*az,bx*az-bz*ax,by*ax-bx*ay};
    float length=__builtin_sqrtf((z[2]*z[2]+z[1]*z[1])+z[0]*z[0]);
    float inverse=length>3.99999987306209e-19f?1.f/length:0.f;
    for(unsigned i=0;i<3;++i)z[i]=z[i]*inverse;
    float y[3]={az*z[1]-ay*z[2],ax*z[2]-z[0]*az,z[0]*ay-z[1]*ax};
    length=__builtin_sqrtf(y[2]*y[2]+(y[1]*y[1]+y[0]*y[0]));
    inverse=length>3.99999987306209e-19f?1.f/length:0.f;
    for(unsigned i=0;i<3;++i)y[i]=y[i]*inverse;
    float x[3]={y[1]*z[2]-y[2]*z[1],y[2]*z[0]-y[0]*z[2],y[0]*z[1]-y[1]*z[0]};
    length=__builtin_sqrtf(x[2]*x[2]+(x[1]*x[1]+x[0]*x[0]));
    inverse=length>3.99999987306209e-19f?1.f/length:0.f;
    for(unsigned i=0;i<3;++i){out[i]=x[i]*inverse;out[3+i]=y[i];out[6+i]=z[i];out[9+i]=matrix[12+i]+offset[i];}
}
}
