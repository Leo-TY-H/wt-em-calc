#pragma once
#include "seeker_filter.h"
namespace wt_sensor {
struct IrWorldDesignation {unsigned char bytes[0x50];};
struct IrInertialState {
    unsigned char valid,padding0[3];float point[3],velocity[3],offset[3];
    unsigned char source_tag,padding1[3];
};
static_assert(sizeof(IrInertialState)==44,"Native navigation state after its property pointer");
struct IrInertialProperties {
    float drift_speed;unsigned char gnss,datalink,padding0[2];
    unsigned reconnect;int channels_max;unsigned char keep_last,padding1[3];
};
static_assert(sizeof(IrInertialProperties)==20,"Native loaded navigation property prefix");
struct IrWorldNoiseTables {unsigned permutation[514];float one[514],two[514][2],three[514][3];};
// 143580e30..14358114c, fixed-seed caller 1444e4bbb/1444e4bc0. The native
// compiler unrolls six LCG draws into affine constants; sequential uint32 LCG
// steps preserve those exact values and the following shuffle's draw order.
inline unsigned ir_initialize_noise(IrWorldNoiseTables& t,unsigned seed=0x42c5ffb1u){
    auto draw=[&](){seed=seed*0x41c64e6du+0x3039u;return float(int((seed>>16)&511u)-256)*.00390625f;};
    for(unsigned i=0;i<256;++i){
        t.permutation[i]=i;t.one[i]=draw();float x=draw(),y=draw(),square=y*y+x*x;
        if(square>0.f){float inverse=1.f/__builtin_sqrtf(square);t.two[i][0]=x*inverse;t.two[i][1]=y*inverse;}
        else{t.two[i][0]=1.f;t.two[i][1]=0.f;}
        x=draw();y=draw();float z=draw();square=z*z+(y*y+x*x);
        if(square>0.f){float inverse=1.f/__builtin_sqrtf(square);t.three[i][0]=x*inverse;t.three[i][1]=y*inverse;t.three[i][2]=z*inverse;}
        else{t.three[i][0]=1.f;t.three[i][1]=t.three[i][2]=0.f;}
    }
    for(unsigned i=255;i>0;--i){seed=seed*0x41c64e6du+0x3039u;unsigned j=(seed>>16)&255u,v=t.permutation[i];t.permutation[i]=t.permutation[j];t.permutation[j]=v;}
    for(unsigned i=0;i<258;++i){t.permutation[i+256]=t.permutation[i];t.one[i+256]=t.one[i];for(unsigned j=0;j<2;++j)t.two[i+256][j]=t.two[i][j];for(unsigned j=0;j<3;++j)t.three[i+256][j]=t.three[i][j];}
    return seed;
}
inline unsigned ir_cvtt_word(float v){return v>=-2147483648.f && v<2147483648.f?unsigned(int(v)):0x80000000u;}
inline float ir_inertial_noise(float coordinate,const IrWorldNoiseTables& t){
    float base=__builtin_floorf(coordinate),fraction=coordinate-base;
    unsigned index=ir_cvtt_word(base);
    float left=fraction*t.one[t.permutation[index&255]],right=(fraction+(-1.f))*t.one[t.permutation[(index+1)&255]];
    float smooth=float((3.0-(double(fraction)+double(fraction)))*double(fraction*fraction));
    return (right-left)*smooth+left;
}
inline float ir_inertial_square(const float* v){return (v[2]*v[2]+v[1]*v[1])+v[0]*v[0];}
inline void ir_inertial_rate(const float* delta,const float* velocity,float* output){
    float square=ir_inertial_square(delta),inverse=square>4.e-19f?1.f/square:0.f;
    output[0]=(velocity[1]*delta[2]-velocity[2]*delta[1])*inverse;
    output[1]=(velocity[2]*delta[0]-velocity[0]*delta[2])*inverse;
    output[2]=(velocity[0]*delta[1]-velocity[1]*delta[0])*inverse;
}
struct IrInertialProjection {unsigned char valid;float direction[3],rate[3],distance,closure;};
// 14550ab90..14550afd1. Distinct receiver/provider frames are retained, even
// though the current optical manager passes the receiver twice.
inline IrInertialProjection ir_inertial_project(const IrInertialState& state,const float* origin,const float* velocity,
        const float* provider_origin,const float* provider_velocity,float rate_limit){
    IrInertialProjection out{};out.valid=state.valid;out.direction[0]=1.f;if(!state.valid)return out;
    float point[3],delta[3],relative[3];for(unsigned j=0;j<3;++j){point[j]=state.offset[j]+state.point[j];delta[j]=point[j]-origin[j];relative[j]=state.velocity[j]-velocity[j];}
    float square=ir_inertial_square(delta),inverse=square>4.e-19f?1.f/square:0.f;
    ir_inertial_rate(delta,relative,out.rate);
    float rate_square=out.rate[2]*out.rate[2]+(out.rate[1]*out.rate[1]+out.rate[0]*out.rate[0]);
    if(rate_square>rate_limit*rate_limit){float scale=rate_limit/__builtin_sqrtf(rate_square);for(unsigned j=0;j<3;++j)out.rate[j]=out.rate[j]*scale;}
    float norm=__builtin_sqrtf(inverse);for(unsigned j=0;j<3;++j)out.direction[j]=delta[j]*norm;
    float provider_delta[3],baseline[3];for(unsigned j=0;j<3;++j){provider_delta[j]=point[j]-provider_origin[j];baseline[j]=origin[j]-provider_origin[j];}
    float provider_range=__builtin_sqrtf(ir_inertial_square(provider_delta)),baseline_range=__builtin_sqrtf(ir_inertial_square(baseline));
    float provider_inverse=provider_range>4.e-19f?1.f/provider_range:0.f,baseline_inverse=baseline_range>4.e-19f?1.f/baseline_range:0.f;
    out.distance=((provider_range+__builtin_sqrtf(square))-baseline_range)*.5f;
    float pv[3],mv[3],bv[3];for(unsigned j=0;j<3;++j){pv[j]=provider_velocity[j]-state.velocity[j];mv[j]=velocity[j]-state.velocity[j];bv[j]=velocity[j]-provider_velocity[j];}
    float provider_speed=((pv[2]*provider_delta[2]+pv[1]*provider_delta[1])+pv[0]*provider_delta[0])*provider_inverse;
    float missile_speed=mv[2]*out.direction[2]+(mv[1]*out.direction[1]+mv[0]*out.direction[0]);
    float baseline_speed=(bv[0]*baseline[0]+bv[1]*baseline[1])*baseline_inverse+(baseline[2]*baseline_inverse)*bv[2];
    out.closure=(baseline_speed+(missile_speed+provider_speed))*.5f;return out;
}
struct IrInertialView {const IrWorldDesignation* records;unsigned count;float origin[3],quaternion[4],velocity[3];};
struct IrInertialUpdate {
    float origin[3],quaternion[4],velocity[3],direction[3],angular_rate[3];
    bool use_seeker,range_valid,designation_valid;float distance,radial_speed,designation_point[3],designation_velocity[3];
    int channel_first,channel_last;unsigned source_mask;float time,dt,lag_limit;
};
inline float ir_nav_float(const unsigned char* p,unsigned offset){float v;__builtin_memcpy(&v,p+offset,4);return v;}
inline unsigned ir_nav_word(const unsigned char* p,unsigned offset){unsigned v;__builtin_memcpy(&v,p+offset,4);return v;}
// Shared selection leaf14550fba0..14550fc35 and the inlined equivalent in
//14550b4f0. Datalink enable is an outer policy, not part of this leaf.
inline int ir_world_select_source(unsigned reconnect,int maximum,unsigned char keep_last,unsigned char source_tag,
        const IrWorldDesignation* records,unsigned count,int first,int last,unsigned mask){
    if((keep_last?last:first)>=maximum)return -1;
    for(unsigned i=0;i<count;++i){const auto* r=records[i].bytes;
        if(!(mask&(1u<<(ir_nav_word(r,0)&31))) || !r[0x10])continue;
        if((reconnect&1)?r[0x48]!=1:r[0x4a]!=source_tag)continue;
        int result;__builtin_memcpy(&result,&i,4);return result;
    }
    return -1;
}
inline int ir_world_select_source(unsigned reconnect,int maximum,unsigned char keep_last,unsigned char source_tag,
        const IrInertialView& view,int first,int last,unsigned mask){
    return ir_world_select_source(reconnect,maximum,keep_last,source_tag,view.records,view.count,first,last,mask);
}
inline const IrWorldDesignation* ir_inertial_select(const IrInertialProperties& p,const IrInertialState& state,
        const IrInertialView& view,const IrInertialUpdate& input){
    if(p.datalink!=1)return nullptr;
    int index=ir_world_select_source(p.reconnect,p.channels_max,p.keep_last,state.source_tag,view,input.channel_first,input.channel_last,input.source_mask);
    return index>=0?view.records+index:nullptr;
}
// Inverse rotation in14550bd55..be5a: Y/Z association differs from the mode
// updater and shared coast helper; do not substitute either of those functions.
inline void ir_inertial_body_direction(const float* q,const float* u,float* v){
    float x=q[0],y=q[1],z=q[2],w=q[3],nw=-2.f*w;
    float a=x*(z+z),b=(z+z)*y,d=y*nw,e=x*nw,c=nw*z,f=(x+x)*y;
    float ww=(w*w+w*w)+(-1.f),xx=(x*x+x*x)+ww,yy=(y*y+y*y)+ww,zz=(z*z+z*z)+ww;
    v[2]=(zz*u[2]+(e+b)*u[1])+(a-d)*u[0];
    v[1]=((b-e)*u[2]+yy*u[1])+(f+c)*u[0];
    v[0]=((d+a)*u[2]+(f-c)*u[1])+xx*u[0];
}
// 14550b4f0..14550bef7. Missing required tables/records are dependencies;
// false leaves all output/state untouched. Output angles use PRE-update LOS;
// output angular rate uses the newly extrapolated point. With seeker tracking,
// angle/rate output storage is preserved, not recomputed.
inline bool ir_inertial_update(const IrInertialProperties& p,IrInertialState& state,const IrInertialView& view,
        const IrInertialUpdate& input,const IrWorldNoiseTables* noise,float* angles,float* rate){
    if(view.count && !view.records)return false;
    const auto* selected=ir_inertial_select(p,state,view,input);const auto* record=selected?selected->bytes:nullptr;
    float fallback[3];for(unsigned j=0;j<3;++j)fallback[j]=record && record[2]==1?ir_nav_float(record,4+j*4):view.origin[j];
    IrInertialState out;__builtin_memcpy(&out,&state,44);float offsets[3],point[3],delta[3],los[3];
    for(unsigned j=0;j<3;++j){offsets[j]=state.offset[j];point[j]=state.point[j]+offsets[j];delta[j]=point[j]-input.origin[j];}
    float length=__builtin_sqrtf(ir_inertial_square(delta));
    if(length>1.e-9f){float inverse=1.f/length;for(unsigned j=0;j<3;++j)los[j]=delta[j]*inverse;}
    else{const float* q=input.quaternion;float first=q[0]*q[0]+q[3]*q[3];los[0]=(first+first)+(-1.f);float y=q[3]*q[2]+q[1]*q[0],z=q[0]*q[2]-q[3]*q[1];los[1]=y+y;los[2]=z+z;}
    if(input.use_seeker){
        out.valid=1;
        if(input.range_valid){
            float displacement[3];for(unsigned j=0;j<3;++j){displacement[j]=input.direction[j]*input.distance;out.point[j]=input.origin[j]+displacement[j];}
            const float* v=input.velocity;const float* d=input.direction;const float* w=input.angular_rate;const float* r=displacement;
            float residual=input.radial_speed-(d[2]*v[2]+(v[1]*d[1]+v[0]*d[0]));
            out.velocity[0]=residual*d[0]+((w[2]*r[1]-r[2]*w[1])+v[0]);
            out.velocity[1]=d[1]*residual+((w[0]*r[2]-r[0]*w[2])+v[1]);
            out.velocity[2]=((w[1]*r[0]+v[2])-r[1]*w[0])+d[2]*residual;
        }else{
            float height=input.designation_valid?input.designation_point[1]:point[1];
            float inverse=magnitude(input.direction[1])>4.e-19f?(height-input.origin[1])/input.direction[1]:0.f;
            out.point[0]=input.direction[0]*inverse+input.origin[0];out.point[1]=height;out.point[2]=input.direction[2]*inverse+input.origin[2];
        }
        for(float& value:out.offset)value=0.f;__builtin_memcpy(&state,&out,44);return true;
    }
    if(input.designation_valid){out.valid=1;__builtin_memcpy(out.point,input.designation_point,12);__builtin_memcpy(out.velocity,input.designation_velocity,12);}
    if(record){
        out.valid=1;float target_velocity[3];for(unsigned j=0;j<3;++j)target_velocity[j]=ir_nav_float(record,0x34+j*4)+view.velocity[j];
        if(record[0x10]==1){float lag=smin(smax(input.time-ir_nav_float(record,0x14),-input.lag_limit),input.lag_limit);for(unsigned j=0;j<3;++j)out.point[j]=target_velocity[j]*lag+ir_nav_float(record,0x18+j*4);}
        else __builtin_memcpy(out.point,fallback,12);
        __builtin_memcpy(out.velocity,target_velocity,12);
    }else if(out.valid!=1){for(unsigned j=0;j<2;++j)angles[j]=0.f;for(unsigned j=0;j<3;++j)rate[j]=0.f;__builtin_memcpy(&state,&out,44);return true;}
    if(!p.gnss){
        if(!noise)return false;
        float scale=(20.293798446655273f*input.dt)*p.drift_speed;
        float samples[3];for(unsigned j=0;j<3;++j)samples[j]=ir_inertial_noise((los[j]*60.f+input.time)*.30000001192092896f,*noise);
        offsets[0]=offsets[0]+scale*samples[0];offsets[1]=offsets[1]+samples[1]*scale;offsets[2]=offsets[2]+samples[2]*scale;
        __builtin_memcpy(out.offset,offsets,12);
    }
    float displacement[3],relative[3];for(unsigned j=0;j<3;++j){out.point[j]=out.velocity[j]*input.dt+out.point[j];displacement[j]=(out.point[j]+offsets[j])-input.origin[j];relative[j]=out.velocity[j]-input.velocity[j];}
    float new_rate[3],body[3];ir_inertial_rate(displacement,relative,new_rate);ir_inertial_body_direction(input.quaternion,los,body);
    float new_angles[2]={game_atan2(-body[2],body[0]),game_atan2(body[1],__builtin_sqrtf(body[2]*body[2]+body[0]*body[0]))};
    __builtin_memcpy(&state,&out,44);__builtin_memcpy(angles,new_angles,8);__builtin_memcpy(rate,new_rate,12);return true;
}
}
