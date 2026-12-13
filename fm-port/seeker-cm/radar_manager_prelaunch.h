#pragma once
#include "radar_manager_flight.h"
#include "ir_world_designation.h"
namespace wt_sensor {
struct RadarPrelaunchControl {unsigned flags;float change_time;RadarTrackingState seeker;IrInertialState navigation;};
//145521cd0..145521d13. Toggle differs from explicit activate145521d20:
//it does not select a designation or reset the seeker state.
inline void radar_prelaunch_toggle(const RadarParentProperties& parent,float time,RadarPrelaunchControl& state){
    if(state.flags){state.flags=parent.permanently_activated?unsigned(parent.lock_after_launch)*32u+48u:0;}
    else if(!parent.permanently_activated){state.flags=0x20;state.change_time=time;}
}
inline void radar_aim_to_designation(const IrWorldAim& aim,const RadarBodyFrame& frame,float range_bias,float closure_bias,RadarDesignation& output){
    RadarDesignation out{};out.present=aim.bytes[0]!=0xff;float direction[3],rate[3];__builtin_memcpy(direction,aim.bytes+0x10,12);__builtin_memcpy(rate,aim.bytes+0x1c,12);
    radar_parent_body(frame.quaternion,direction,out.direction);radar_parent_body(frame.quaternion,rate,out.angular_rate);out.range_valid=aim.bytes[0x28];out.range=range_bias+ir_nav_float(aim.bytes,0x2c);
    out.closure_valid=1;if(!aim.bytes[0x34]){out.closure=-ir_nav_float(aim.bytes,0x30);out.closure_valid=out.range_valid;}else out.closure=ir_nav_float(aim.bytes,0x38);
    out.closure=out.closure+closure_bias;__builtin_memcpy(&out.target_id,aim.bytes+0x58,4);output=out;
}
// 145521d20 activation. The launcher's record span is an actual input, and
//143666d20 chooses its preferred/fallback source in native order. Permanent
// activation changes only the flags; deactivation changes only flags as well.
inline bool radar_prelaunch_activate(const RadarParentProperties& parent,const RadarSeekerProperties& p,bool active,
        const RadarBodyFrame& frame,const IrWorldDesignation* records,unsigned long long count,
        const IrWorldAimServices& aim_services,RadarPrelaunchControl& state){
    if(parent.permanently_activated==1){state.flags=unsigned(parent.lock_after_launch)*0x20u+0x30u;return true;}
    if(!active){state.flags=0;return true;}if(count && !records)return false;
    float body[14]{};__builtin_memcpy(body,frame.position,12);__builtin_memcpy(body+3,frame.quaternion,16);__builtin_memcpy(body+7,frame.velocity,12);body[13]=frame.time;
    unsigned filter=p.family==1?0xff1fu:p.family==2?0xfeffu:0xff9fu;IrWorldAim aim{};
    if(ir_world_select_aim(body,records,count,p.designation_mask,filter&p.designation_mask,aim,aim_services))return false;
    RadarDesignation designation;radar_aim_to_designation(aim,frame,0.f,0.f,designation);designation.present=1;designation.target_id=0;
    designation.range=ir_nav_float(aim.bytes,0x2c);designation.closure=aim.bytes[0x34]?ir_nav_float(aim.bytes,0x38):-ir_nav_float(aim.bytes,0x30);
    RadarPrelaunchControl next=state;if(!radar_activate_designation(p.channels[0],next.seeker,frame,designation))return false;
    next.seeker.visibility_valid=0;next.flags=0x20;next.change_time=frame.time;state=next;return true;
}
// 1455221b0 prelaunch wrapper. Source frame uses the original body frame before
// the supplied launcher offsets are added to the receiver's old/new frames.
// Services::prelaunch_illumination must pass prediction=(mode==2) to1455218d0;
// Services::mode is the same current radar-mode binding used in flight.
template<class Services> inline bool radar_prelaunch_step(const RadarParentProperties& parent,const RadarSeekerProperties& p,
        const IrInertialProperties& navigation_properties,const IrWorldAim& aim,unsigned mode,
        const RadarBodyFrame& previous,const RadarBodyFrame& current,const float* position_offset,const float* velocity_offset,
        float range_bias,float closure_bias,float age,bool suppress,RadarPrelaunchControl& state,RadarModeOutput& output,Services& services){
    RadarDesignation designation;radar_aim_to_designation(aim,current,range_bias,closure_bias,designation);RadarPrelaunchControl next=state;RadarIllumination illumination;
    if(!p.semi_active)illumination=radar_own_illumination(current,next.seeker);
    else if(!services.prelaunch_illumination(parent,p,navigation_properties,next.navigation,current.time,mode==2,illumination))return false;
    RadarBodyFrame old=previous,body=current;for(unsigned j=0;j<3;++j){old.position[j]=previous.position[j]+position_offset[j];old.velocity[j]=previous.velocity[j]+velocity_offset[j];body.position[j]=position_offset[j]+current.position[j];body.velocity[j]=velocity_offset[j]+current.velocity[j];}
    RadarModeOutput out=output;out.reported.count=0;
    if(!services.mode(p,next.seeker,old,body,mode,designation,illumination,suppress,age,next.change_time,out))return false;
    state=next;output=out;return true;
}
}
