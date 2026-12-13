#pragma once
#include "ir_manager.h"
namespace wt_sensor {
struct IrManagerProviderPose {double position[3];float quaternion[4];};
struct IrManagerProviderBindings {
    void* context;
    bool (*pose)(void*,IrManagerProviderPose&); // Actual virtual +68, called twice.
    bool (*velocity)(void*,double*);           // Actual virtual +80.
    const IrWorldNoiseTables* noise;
    float lag_limit;                          // Loaded global147b24688.
};
// Primary manager calls14550ab90 with the missile frame twice (monostatic
// geometry), retaining the shared helper's bistatic capability for radar.
inline unsigned ir_manager_project(const float* body,const unsigned char* navigation,float limit,IrInertialDirection& output){
    IrInertialState state;__builtin_memcpy(&state,navigation,44);
    auto projected=ir_inertial_project(state,body,body+7,body,body+7,limit);
    __builtin_memcpy(output.direction,projected.direction,12);__builtin_memcpy(output.rate,projected.rate,12);
    output.distance=projected.distance;output.closure=projected.closure;return projected.valid?1:0;
}
// Exact provider getter/14550b4f0 connection in14402dd1a..14402dedc and
// 14402ee29..14402efb5. Angle/rate output storage is the actual seeker result.
inline unsigned ir_manager_provider_update(unsigned char* manager,const unsigned char* flight,
        const IrManagerContext& context,bool tracking,float dt,float* angles,float* rate,
        const IrManagerProviderBindings& provider){
    if(!provider.pose || !provider.velocity)return 2;
    IrInertialView view{};view.records=context.designations;view.count=context.designation_count;
    IrManagerProviderPose pose;
    if(!provider.pose(provider.context,pose))return 2;
    for(unsigned j=0;j<3;++j)view.origin[j]=float(pose.position[j]);
    if(!provider.pose(provider.context,pose))return 2;
    __builtin_memcpy(view.quaternion,pose.quaternion,16);
    double velocity[3];if(!provider.velocity(provider.context,velocity))return 2;
    for(unsigned j=0;j<3;++j)view.velocity[j]=float(velocity[j]);
    IrInertialProperties props;__builtin_memcpy(&props,flight+0x1f4,20);
    IrInertialState state;__builtin_memcpy(&state,manager+0x150,44);
    IrInertialUpdate input{};__builtin_memcpy(input.origin,context.body,12);__builtin_memcpy(input.quaternion,context.body+3,16);__builtin_memcpy(input.velocity,context.body+7,12);
    input.use_seeker=tracking;__builtin_memcpy(input.direction,manager+0xf4,12);__builtin_memcpy(input.angular_rate,manager+0x100,12);
    input.range_valid=false;input.distance=0.f;input.radial_speed=0.f;
    input.designation_valid=manager[0xa]!=0;__builtin_memcpy(input.designation_point,manager+0xc,12);
    // The native source is twelve zero bytes at147334fb0.
    for(float& value:input.designation_velocity)value=0.f;
    input.channel_first=context.counters[0];input.channel_last=context.counters[1];
    unsigned short mask;__builtin_memcpy(&mask,flight+0x106,2);input.source_mask=mask;
    input.time=context.body[13];input.dt=dt;input.lag_limit=provider.lag_limit;
    if(!ir_inertial_update(props,state,view,input,provider.noise,angles,rate))return 2;
    __builtin_memcpy(manager+0x150,&state,44);return 0;
}
}
