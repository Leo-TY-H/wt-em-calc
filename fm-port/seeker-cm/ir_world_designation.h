#pragma once
#include "ir_world_inertial.h"
namespace wt_sensor {
struct IrWorldAim {unsigned char bytes[0x5c];};
struct IrWorldAimServices {
    void* context;
    unsigned (*record)(void*,const float*,const IrWorldDesignation&,IrWorldAim&); //143666960
    bool lag_limit_present;float lag_limit; //global147b24688, required by built-in producer
};
//143666960..143666d1d. The non-point branch has zero reported range, even
//though normalization computes a direction-vector length internally.
inline void ir_world_record_aim(const float* body,const IrWorldDesignation& record,float lag_limit,IrWorldAim& out){
    const auto* r=record.bytes;auto* a=out.bytes;a[0]=r[0];
    float lag=smin(smax(body[13]-ir_nav_float(r,0x14),-lag_limit),lag_limit),origin[3],direction[3],rate[3];
    float relative_velocity[3];for(unsigned j=0;j<3;++j){
        origin[j]=body[7+j]*lag+(r[2]?ir_nav_float(r,4+j*4):body[j]);
        relative_velocity[j]=ir_nav_float(r,0x34+j*4);
    }
    __builtin_memcpy(a+4,origin,12);float distance=0.f,radial=0.f,inverse=1.f;
    if(r[0x10]==1){
        for(unsigned j=0;j<3;++j)direction[j]=((relative_velocity[j]+body[7+j])*lag-origin[j])+ir_nav_float(r,0x18+j*4);
        distance=smax(__builtin_sqrtf((direction[2]*direction[2]+direction[1]*direction[1])+direction[0]*direction[0]),1.f);inverse=1.f/distance;
        for(float& value:direction)value=value*inverse;
        radial=relative_velocity[2]*direction[2]+(relative_velocity[1]*direction[1]+relative_velocity[0]*direction[0]);a[0x28]=1;
    }else{
        for(unsigned j=0;j<3;++j)direction[j]=relative_velocity[j]*lag+ir_nav_float(r,0x24+j*4);
        float norm=__builtin_sqrtf((direction[2]*direction[2]+direction[1]*direction[1])+direction[0]*direction[0]);
        float scale=norm>4.e-19f?1.f/norm:0.f;for(float& value:direction)value=value*scale;a[0x28]=0;
    }
    rate[0]=(relative_velocity[1]*direction[2]-relative_velocity[2]*direction[1])*inverse;
    rate[1]=(direction[0]*relative_velocity[2]-relative_velocity[0]*direction[2])*inverse;
    rate[2]=(direction[1]*relative_velocity[0]-direction[0]*relative_velocity[1])*inverse;
    __builtin_memcpy(a+0x10,direction,12);__builtin_memcpy(a+0x1c,rate,12);__builtin_memcpy(a+0x2c,&distance,4);__builtin_memcpy(a+0x30,&radial,4);
    float closure=0.f;a[0x34]=r[0x30]==1;
    if(a[0x34])closure=-(relative_velocity[0]*direction[0]+(relative_velocity[2]*direction[2]+relative_velocity[1]*direction[1]));
    __builtin_memcpy(a+0x38,&closure,4);
    for(unsigned j=0;j<3;++j){float point=direction[j]*distance+origin[j],velocity=relative_velocity[j]+body[7+j];__builtin_memcpy(a+0x3c+j*4,&point,4);__builtin_memcpy(a+0x48+j*4,&velocity,4);}
    a[0x54]=r[0x4a];a[0x55]=r[0x48];__builtin_memcpy(a+0x58,r+0x4c,4);
}
//143666d20..143666e81. The preferred pass requires exactly byte49==1;
//the fallback pass does not require validity, association or a channel match.
inline unsigned ir_world_select_aim(const float* body,const IrWorldDesignation* records,unsigned long long count,
        unsigned preferred_mask,unsigned fallback_mask,IrWorldAim& out,const IrWorldAimServices& services){
    if(!body || (count && !records))return 2;
    const IrWorldDesignation* selected=nullptr;
    for(unsigned long long i=0;i<count;++i){const auto& row=records[i];if(row.bytes[0x49]==1 && (preferred_mask>>(ir_nav_word(row.bytes,0)&31)&1)){selected=&row;break;}}
    if(!selected)for(unsigned long long i=0;i<count;++i)if(fallback_mask>>(ir_nav_word(records[i].bytes,0)&31)&1){selected=records+i;break;}
    if(selected){
        if(services.record)return services.record(services.context,body,*selected,out);
        if(!services.lag_limit_present)return 2;
        ir_world_record_aim(body,*selected,services.lag_limit,out);return 0;
    }
    IrWorldAim result=out;auto* r=result.bytes;r[0]=255;__builtin_memcpy(r+4,body,12);
    float x=body[3],y=body[4],z=body[5],w=body[6];
    float dz=x*z-w*y;dz=dz+dz;float dy=z*w+y*x;dy=dy+dy;float dx=w*w+x*x;dx=(dx+dx)+(-1.f);
    float norm=__builtin_sqrtf((dz*dz+dy*dy)+dx*dx),inverse=norm>4.e-19f?1.f/norm:0.f;
    float direction[3]={dx*inverse,dy*inverse,dz*inverse};__builtin_memcpy(r+0x10,direction,12);
    r[0x55]=0;__builtin_memset(r+0x1c,0,8);__builtin_memset(r+0x21,0,8);__builtin_memset(r+0x2c,0,8);r[0x34]=0;
    __builtin_memset(r+0x38,0,16);__builtin_memset(r+0x44,0,16);unsigned invalid=0xffffffffu;__builtin_memcpy(r+0x58,&invalid,4);out=result;return 0;
}
struct IrInertialDesignation {
    const float *origin,*velocity,*direction,*rate,*point,*point_velocity;
    bool use_seeker,range_valid,designation_valid;float distance,radial_speed;
    unsigned char source_tag;
};
//14550b1f0..14550b4e4. Initialization differs from the flight update: when
//range is absent it computes a velocity as well as the plane-intersected point.
inline void ir_inertial_designate(IrInertialState& state,const IrInertialDesignation& q){
    if(q.use_seeker){
        state.valid=1;const auto* d=q.direction;const auto* w=q.rate;const auto* v=q.velocity;const auto* p=q.origin;
        if(q.range_valid){
            for(unsigned j=0;j<3;++j)state.point[j]=d[j]*q.distance+p[j];
            float z=(w[1]*d[0]-w[0]*d[1])*q.distance;
            float y=(w[0]*d[2]-w[2]*d[0])*q.distance;
            float x=(w[2]*d[1]-w[1]*d[2])*q.distance;
            state.velocity[2]=(d[2]*q.radial_speed+z)+v[2];
            state.velocity[1]=(d[1]*q.radial_speed+v[1])+y;
            state.velocity[0]=(d[0]*q.radial_speed+x)+v[0];
        }else{
            float height=q.point[1],scale=magnitude(d[1])>4.e-19f?(height-p[1])/d[1]:0.f;
            state.point[0]=d[0]*scale+p[0];state.point[1]=height;state.point[2]=d[2]*scale+p[2];
            float dy=height-p[1],dx=state.point[0]-p[0],dz=state.point[2]-p[2];
            float dot=d[2]*v[2]+(d[1]*v[1]+d[0]*v[0]);
            state.velocity[2]=(dx*w[1]+v[2])-(d[2]*dot+dy*w[0]);
            state.velocity[1]=(w[0]*dz+v[1])-(d[1]*dot+dx*w[2]);
            state.velocity[0]=(w[2]*dy+v[0])-(dot*d[0]+dz*w[1]);
        }
    }else if(q.designation_valid){state.valid=1;__builtin_memcpy(state.point,q.point,12);__builtin_memcpy(state.velocity,q.point_velocity,12);}
    else state.valid=0;
    __builtin_memset(state.offset,0,12);state.source_tag=q.source_tag;
}
}
