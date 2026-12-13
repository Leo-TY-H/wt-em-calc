#pragma once
#include "radar_properties.h"
#include "optical_modes.h"
namespace wt_sensor {
struct RadarReportedTarget {int id;float weight;};
struct RadarReportBuffer {unsigned count;RadarReportedTarget slots[8];};
static_assert(sizeof(RadarReportBuffer)==68,"Current radar report count plus eight persistent slots");
struct RadarObservationResult {
    bool available;float measurement[3],range,closure,strength;int target_id;unsigned channel;
};
struct RadarModeOutput {RadarTrackingOutput head;bool tracking;float strength;RadarReportBuffer reported;};
struct RadarModeSettings {float visibility_timeout;unsigned char include_gap_after_reject;bool authored_rate;};
enum class RadarModeStatus {ok,dependency};
// Full native numerical chronology of 1441585e0. Services::observe performs
// 1441557d0 and Services::search performs the mode-7 scene/candidate section;
// both must return false ONLY for an unimplemented input dependency. Native
// no-detection is observation.available=false and still carries all side effects.
// The source/frame/context inputs belong to the service object; no permanent
// illumination=true or ideal target measurement is supplied by this manager.
// limit_age is native param8 (missile age), NOT time since phase activation.
// Native param11 is a separate scan epoch owned by Services::search.
template<class Services,class Math> inline RadarModeStatus radar_mode_update(const RadarSeekerProperties& p,
        RadarTrackingState& state,const RadarBodyFrame& old_frame,const RadarBodyFrame& frame,unsigned mode,
        const RadarDesignation& designation,bool suppress,float limit_age,const RadarModeSettings& settings,
        RadarModeOutput& output,Services& services,Math& math){
    if(!p.mode_count || p.mode_count>2 || state.channel>=p.mode_count)return RadarModeStatus::dependency;
    RadarTrackingState next=state;RadarModeOutput out=output;float dt=frame.time-old_frame.time;
    out.tracking=false;out.strength=0.f;for(float& v:out.head.angular_rate)v=0.f;
    auto finish=[&](){state=next;output=out;return RadarModeStatus::ok;};
    auto park=[&](){
        const auto& t=p.channels[0].tracking;next.shared.angles[0]=t.shared.park[0];next.shared.angles[1]=t.shared.park[1];
        optical_boresight(frame.quaternion,next.shared.angles,next.shared.direction);for(float& v:next.shared.rate)v=0.f;
        next.channel=0;next.range_valid=0;next.range=t.distance.signal_width_min*.5f+t.distance.minimum;next.range_rate=0.f;
        next.closure_valid=0;next.closure=.5f*t.doppler.signal_width_min+t.doppler.minimum;next.closure_rate=0.f;next.associated_id=-1;
    };
    auto pre_slew=[&](bool lock,bool authored){float local[3];mode_body_direction(frame.quaternion,next.shared.direction,local);shared_slew(p.channels[0].tracking.shared,local,next.shared.angles,dt,lock,authored);};
    auto invalidate=[&](){if(settings.visibility_timeout+next.visibility_time<frame.time)next.visibility_valid=0;};
    auto observe_loop=[&](bool collect,bool store_channel,RadarObservationResult& observation){
        observation.available=false;
        for(unsigned channel=0;channel<p.mode_count;++channel){
            if(!services.observe(channel,collect,next,old_frame,frame,observation,out.reported))return false;
            out.strength=observation.strength;
            if(observation.available){observation.channel=channel;if(store_channel)next.channel=channel;return true;}
        }
        if(store_channel)next.channel=0;return true;
    };
    auto report_head=[&](){__builtin_memcpy(out.head.angles,next.shared.angles,8);__builtin_memcpy(out.head.angular_rate,next.shared.rate,12);};
    auto project=[&](float& position,float& velocity){
        const float* d=next.shared.direction;float dp[3],dv[3];
        for(unsigned j=0;j<3;++j){dp[j]=(frame.position[j]-old_frame.position[j])*d[j];dv[j]=(frame.velocity[j]-old_frame.velocity[j])*d[j];}
        position=dp[2]+(dp[1]+dp[0]);velocity=(dv[2]+dv[1])+dv[0];
        next.range=next.range-position;next.closure=next.closure+velocity;
    };
    auto fallback_channels=[&](float position,float velocity){
        const auto& t=p.channels[next.channel].tracking;const float* d=next.shared.direction;
        if(t.doppler.present==0){
            float acceleration=0.f;
            if(dt>4.e-19f){float prior=old_frame.velocity[2]*d[2]+(old_frame.velocity[1]*d[1]+old_frame.velocity[0]*d[0]);acceleration=((next.closure+next.range_rate)-(velocity+prior))/dt;}
            next.closure_rate=acceleration;
            next.closure=(d[0]*frame.velocity[0]-next.range_rate)+(d[2]*frame.velocity[2]+d[1]*frame.velocity[1]);
        }
        if(t.distance.present==0){next.range=(position+next.range)-dt*next.closure;next.range_rate=(d[0]*frame.velocity[0]-next.closure)+(d[2]*frame.velocity[2]+d[1]*frame.velocity[1]);}
    };
    if(mode==0 || !(dt>=1.e-5f)){next.gap=0.f;park();next.target_id=-1;next.target_value=-1.f;return finish();}
    bool designated=designation.present==1;
    if(mode==1){
        if(designated){auto r=radar_apply_designation(p.channels[0],next,frame,designation,dt);if(r==RadarTrackingResult::math_dependency)return RadarModeStatus::dependency;out.tracking=r==RadarTrackingResult::accepted;}
        else{park();out.tracking=true;}return finish();
    }
    if(mode==2){
        next.visibility_valid=1;next.visibility_clear=1;next.visibility_weight=1.f;RadarTrackingState saved=next;
        if(designated){auto r=radar_apply_designation(p.channels[0],next,frame,designation,dt);if(r==RadarTrackingResult::math_dependency)return RadarModeStatus::dependency;out.tracking=r==RadarTrackingResult::accepted;}
        else{park();out.tracking=true;}
        RadarObservationResult observation{};
        if(!suppress && !observe_loop(false,false,observation))return RadarModeStatus::dependency;
        // Native saves/restores exactly +0..+4b; cache-time and visibility live
        // beyond this prefix and retain actual observation writes.
        __builtin_memcpy(&next,&saved,0x4c);return finish();
    }
    if(mode==3){
        next.visibility_valid=0;bool admitted=true;
        if(designated){auto r=radar_apply_designation(p.channels[0],next,frame,designation,dt);if(r==RadarTrackingResult::math_dependency)return RadarModeStatus::dependency;admitted=r==RadarTrackingResult::accepted;}
        else park();
        RadarObservationResult observation{};
        if(!suppress && admitted && !observe_loop(false,true,observation))return RadarModeStatus::dependency;
        out.tracking=observation.available;
        if(observation.available){
            if(!designated){float zero[3]{};shared_reseed(p.channels[0].tracking.shared,frame.quaternion,observation.measurement,zero,next.shared);
                auto r=radar_tracking_measure(p.channels[next.channel].tracking,next,frame.quaternion,observation.measurement,observation.range,observation.closure,dt,limit_age,settings.include_gap_after_reject,settings.authored_rate,out.head,math);
                if(r==RadarTrackingResult::math_dependency)return RadarModeStatus::dependency;}
            next.gap=0.f;if(p.use_target_id==1)next.associated_id=observation.target_id;
        }else{next.gap=dt+next.gap;if(p.prolongation<=next.gap && next.associated_id!=-1)park();}
        return finish();
    }
    if(mode==4){
        invalidate();pre_slew(true,settings.authored_rate);
        if(designated){
            auto r=radar_apply_designation(p.channels[0],next,frame,designation,dt);if(r==RadarTrackingResult::math_dependency)return RadarModeStatus::dependency;
            RadarObservationResult observation{};
            if(!suppress && r==RadarTrackingResult::accepted && !observe_loop(false,true,observation))return RadarModeStatus::dependency;
            if(observation.available){next.gap=0.f;out.tracking=true;}
            else{next.gap=dt+next.gap;out.tracking=next.gap<p.prolongation || suppress;}
            return finish();
        }
        // The original actually recurses into mode 8 and initializes outputs
        // again, after the mode-4 preslew. Keep the two separate slew calls.
        auto status=radar_mode_update(p,next,old_frame,frame,8,designation,suppress,limit_age,settings,out,services,math);
        if(status!=RadarModeStatus::ok)return status;return finish();
    }
    if(mode==5 || mode==6){
        if(designated){auto r=radar_apply_designation(p.channels[0],next,frame,designation,dt);if(r==RadarTrackingResult::math_dependency)return RadarModeStatus::dependency;}
        else{
            pre_slew(false,false);float dp[3],dv[3];const float* d=next.shared.direction;
            for(unsigned j=0;j<3;++j){dp[j]=(old_frame.position[j]-frame.position[j])*d[j];dv[j]=(frame.velocity[j]-old_frame.velocity[j])*d[j];}
            const auto& t=p.channels[next.channel].tracking;
            next.range=((dp[2]+dp[1])+next.range)+(next.range_rate*dt+dp[0]);
            if(t.distance.present==1 && next.range_valid)next.range=radar_axis_clamp(next.range,t.distance);
            next.closure=(((dv[2]+dv[1])+next.closure)+dv[0])+next.closure_rate*dt;
            if(t.doppler.present==1 && next.closure_valid)next.closure=radar_axis_clamp(next.closure,t.doppler);
            shared_update(t.shared,frame.quaternion,nullptr,next.shared,dt,false,settings.authored_rate,true);report_head();
        }
        next.gap=dt+next.gap;if(mode==6 && next.gap>p.prolongation)next.associated_id=-1;
        return finish();
    }
    if(mode==7){
        RadarObservationResult observation{};
        if(!suppress){
            pre_slew(false,false);
            if(!services.search(p,next,old_frame,frame,observation,out.reported))return RadarModeStatus::dependency;
            out.strength=observation.strength;
        }
        float position,velocity;project(position,velocity);bool accepted=false;
        if(observation.available){
            if(observation.channel>=p.mode_count)return RadarModeStatus::dependency;
            float rate[3];__builtin_memcpy(rate,next.shared.rate,12);
            shared_reseed(p.channels[0].tracking.shared,frame.quaternion,observation.measurement,rate,next.shared);next.channel=observation.channel;
            auto r=radar_tracking_measure(p.channels[next.channel].tracking,next,frame.quaternion,observation.measurement,observation.range,observation.closure,dt,limit_age,settings.include_gap_after_reject,settings.authored_rate,out.head,math);
            if(r==RadarTrackingResult::math_dependency)return RadarModeStatus::dependency;accepted=r==RadarTrackingResult::accepted;
        }
        if(accepted){fallback_channels(position,velocity);next.gap=0.f;out.tracking=true;}
        else{radar_tracking_coast(p.channels[next.channel].tracking,next,frame.quaternion,dt,settings.authored_rate,out.head);next.gap=dt+next.gap;if(next.gap>p.prolongation)next.associated_id=-1;}
        return finish();
    }
    // Native unknown nonzero modes also enter this mode-8 arm at144159171.
    invalidate();float position,velocity;project(position,velocity);pre_slew(false,false);
    RadarObservationResult observation{};bool accepted=false;
    if(!suppress){
        if(!observe_loop(true,true,observation))return RadarModeStatus::dependency;
        if(observation.available){
            if(next.gap>p.reset_time){float zero[3]{};shared_reseed(p.channels[0].tracking.shared,frame.quaternion,observation.measurement,zero,next.shared);}
            auto r=radar_tracking_measure(p.channels[next.channel].tracking,next,frame.quaternion,observation.measurement,observation.range,observation.closure,dt,limit_age,settings.include_gap_after_reject,settings.authored_rate,out.head,math);
            if(r==RadarTrackingResult::math_dependency)return RadarModeStatus::dependency;accepted=r==RadarTrackingResult::accepted;
        }
    }
    if(accepted){fallback_channels(position,velocity);next.gap=0.f;out.tracking=true;}
    else{radar_tracking_coast(p.channels[next.channel].tracking,next,frame.quaternion,dt,settings.authored_rate,out.head);next.gap=dt+next.gap;out.tracking=suppress || next.gap<p.prolongation;}
    return finish();
}
}
