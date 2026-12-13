#pragma once
#include "weapon_random.h"
namespace wt_sensor {
// Common launch-record arithmetic 1414361b0..1414374d0. Attachment and motion
// provider results are explicit inputs; registry validity is resolved upstream.
// All numeric inputs are finite native-domain values. Preserve caller padding.
struct LaunchGeometry {float position[3],quaternion[4],velocity[3],omega[3];};
static_assert(sizeof(LaunchGeometry)==52,"Native thirteen-float release state");
inline void launch_compose_basis(const float* owner,const float* local,float* matrix){
    for(unsigned col=0;col<3;++col)for(unsigned row=0;row<3;++row)
        matrix[col*3+row]=(owner[row]*local[col*3]+owner[3+row]*local[col*3+1])+owner[6+row]*local[col*3+2];
}
inline float launch_quaternion_error(float value,float target){float d=(value+value)-target;return d*d;}
inline void launch_matrix_quaternion(const float* matrix,float* q){
    float a[3],b[3],c[3];__builtin_memcpy(a,matrix,12);__builtin_memcpy(b,matrix+3,12);__builtin_memcpy(c,matrix+6,12);
    float positive=((b[1]*a[0])*c[2]+(c[1]*b[0])*a[2])+(a[1]*c[0])*b[2];
    float negative=((a[1]*b[0])*c[2]+(b[1]*c[0])*a[2])+(c[1]*a[0])*b[2];
    if(positive<negative)for(float& v:c)v=-v;
    float diagonal[4]={(a[0]+1.f)-(c[2]+b[1]),(b[1]+1.f)-(a[0]+c[2]),(1.f-(a[0]+b[1]))+c[2],(c[2]+b[1])+(a[0]+1.f)};
    float roots[4];for(unsigned i=0;i<4;++i)roots[i]=diagonal[i]>0.f?__builtin_sqrtf(diagonal[i])*.5f:0.f;
    float best=0x1.fffffep127f;for(unsigned i=0;i<4;++i)q[i]=0.f;
    for(unsigned sx=0;sx<2;++sx)for(unsigned sy=0;sy<2;++sy)
    for(unsigned sz=0;sz<2;++sz)for(unsigned sw=0;sw<2;++sw){
        float x=sx?-roots[0]:roots[0],y=sy?-roots[1]:roots[1],z=sz?-roots[2]:roots[2],w=sw?-roots[3]:roots[3];
        float xy=x*y,xz=x*z,xw=x*w,yz=y*z,yw=y*w,zw=z*w;
        float e01=launch_quaternion_error(xy-zw,b[0]),e02=launch_quaternion_error(yw+xz,c[0]);
        float e10=launch_quaternion_error(xy+zw,a[1]),e12=launch_quaternion_error(yz-xw,c[1]);
        float e20=launch_quaternion_error(xz-yw,a[2]),e21=launch_quaternion_error(yz+xw,b[2]);
        float score=sz==sw?((e12+e02)+(e10+e01))+(e21+e20):((e12+e10)+(e02+e01))+(e21+e20);
        if(score<best){best=score;q[0]=x;q[1]=y;q[2]=z;q[3]=w;}
    }
    float squared=(q[3]*q[3]+q[2]*q[2])+(q[1]*q[1]+q[0]*q[0]);
    float inverse=squared!=0.f?1.f/__builtin_sqrtf(squared):0.f;
    for(unsigned i=0;i<4;++i)q[i]=q[i]*inverse;
}
inline LaunchGeometry launch_geometry(const float* owner,const float* attachment,const float* rate,
                                      const float* velocity,const float* extra_omega,
                                      const float* mount_basis,const float* mount_velocity){
    LaunchGeometry result{};float matrix[9];launch_compose_basis(owner,attachment,matrix);launch_matrix_quaternion(matrix,result.quaternion);
    float tx=attachment[9],ty=attachment[10],tz=attachment[11];
    result.position[0]=(owner[0]*tx+owner[9])+(owner[6]*tz+owner[3]*ty);
    result.position[1]=(owner[4]*ty+owner[1]*tx)+(owner[10]+owner[7]*tz);
    result.position[2]=(owner[5]*ty+owner[2]*tx)+(owner[11]+owner[8]*tz);
    float a=rate[0],b=rate[1],c=rate[2];
    float local[3]={ty*c-tz*b,a*tz-tx*c,tx*b-ty*a};
    for(unsigned i=0;i<3;++i)result.velocity[i]=((owner[i]*local[0]+owner[3+i]*local[1])+owner[6+i]*local[2])+velocity[i];
    float extra2=(mount_velocity[0]*mount_velocity[0]+mount_velocity[1]*mount_velocity[1])+mount_velocity[2]*mount_velocity[2];
    if(extra2>0.f){
        launch_compose_basis(owner,mount_basis,matrix);
        for(unsigned i=0;i<3;++i){
            float v=(matrix[i]*mount_velocity[0]+matrix[3+i]*mount_velocity[1])+matrix[6+i]*mount_velocity[2];
            result.velocity[i]=v+result.velocity[i];
        }
    }
    float x=result.quaternion[0],y=result.quaternion[1],z=result.quaternion[2],w=result.quaternion[3];
    float base=(w*w+w*w)+-1.f;
    float xx=(x*x+x*x)+base,yy=(y*y+y*y)+base,zz=(z*z+z*z)+base;
    float zx=z*(x+x),zy=(z+z)*y,yx=(x+x)*y,nw=-2.f*w,wy=nw*y,wx=nw*x,wz=nw*z;
    result.omega[0]=((xx*a+(yx-wz)*b)+(wy+zx)*c)+extra_omega[0];
    result.omega[1]=(((wz+yx)*a+yy*b)+(zy-wx)*c)+extra_omega[1];
    result.omega[2]=(((zx-wy)*a+(zy+wx)*b)+zz*c)+extra_omega[2];
    return result;
}
struct LaunchRecordInputs {
    float owner_frame[12],attachment[12],rate[3],velocity[3],extra_omega[3],mount_basis[9],mount_velocity[3],surface_velocity[3];
    float time,perturbation,context_scalar;
    u32 launcher_group,launcher_index,fallback_property,selected_property;
    int synchronized_count,total_count;
    unsigned char owner_status,context_flag,token,context_secondary_flag,special_flag;
    bool rocket,native_gun_class,selected_property_valid;
};
template<class T> inline void launch_store(unsigned char* out,unsigned offset,T value){__builtin_memcpy(out+offset,&value,sizeof(value));}
// Dispatcher 1414377f6..14143791c. Defined stores only; native padding survives.
inline void initialize_launch_record(unsigned char* record,unsigned long long allocator_identity){
    launch_store(record,0,0ull);record[8]=0;
    __builtin_memset(record+0xc,0,0x3d);record[0x49]=5;
    __builtin_memset(record+0x4c,0,32);record[0x6c]=0;launch_store(record,0x70,1.f);
    for(unsigned start=0x78;start<=0xb8;start+=0x20){
        launch_store(record,start,0ull);launch_store(record,start+8,0u);
        launch_store(record,start+0x10,0ull);launch_store(record,start+0x18,allocator_identity);
    }
    launch_store(record,0xd8,static_cast<unsigned short>(0));launch_store(record,0xdc,0u);
    record[0xe0]=0;launch_store(record,0xe4,0ull);record[0xec]=0;launch_store(record,0xf0,0xffffffffu);
}
// The current record is 0xf8 bytes. Its property ID is at +f0, not the old +ec.
// Auxiliary context+58 serialization is a separate service; this entry handles
// the absent auxiliary source used by its documented boundary.
inline void build_launch_record(const LaunchRecordInputs& p,u32& global_seed,unsigned char* record){
    LaunchGeometry g=launch_geometry(p.owner_frame,p.attachment,p.rate,p.velocity,p.extra_omega,p.mount_basis,p.mount_velocity);
    record[8]=p.owner_status;global_seed+=0x9e3779b9u;
    launch_store(record,0xc,weapon_hash_word(global_seed)>>1);
    launch_store(record,0x10,(p.launcher_group<<16)|(p.launcher_index&0xffffu));
    __builtin_memcpy(record+0x14,&g,sizeof(g));record[0x48]=p.context_flag;record[0x49]=p.rocket?1:255;
    launch_store(record,0x4c,p.time);launch_store(record,0x50,p.perturbation);__builtin_memcpy(record+0x54,p.surface_velocity,12);
    float squared=(p.owner_frame[3]*p.owner_frame[3]+p.owner_frame[4]*p.owner_frame[4])+p.owner_frame[5]*p.owner_frame[5];
    float length=__builtin_sqrtf(squared),inverse=length>3.99999987306209e-19f?1.f/length:0.f;
    for(unsigned i=0;i<3;++i)launch_store(record,0x60+i*4,p.owner_frame[3+i]*inverse);
    record[0x6c]=p.token;launch_store(record,0x70,p.context_scalar);record[0xd8]=0;record[0xd9]=p.context_secondary_flag;record[0xe0]=p.special_flag;
    launch_store(record,0xe4,p.total_count<p.synchronized_count?p.total_count:p.synchronized_count);launch_store(record,0xe8,p.total_count);
    launch_store(record,0xf0,p.native_gun_class && p.selected_property_valid?p.selected_property:p.fallback_property);
}
}
