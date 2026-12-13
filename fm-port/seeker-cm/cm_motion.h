#pragma once
#include "response_math.h"
namespace wt_sensor {
// Current projectile body record; padding/tail is carried, not regenerated.
struct CmBody {
    float position[3],quaternion[4],velocity[3],omega[3],time;
    unsigned seed;float body_random,clocks[4];
    unsigned char water,translation,padding[2];
    float distance,water_distance,density_slot,surface_depth,immersion;
    unsigned char tail[20];
};
static_assert(sizeof(CmBody)==0x7c,"Current body image");
struct CmPropulsionState {
    float fins3b4[2],orientation3bc[2],factors3c4[4];
    float force60c[3],torque618[3],mass_lost62c,clock_rates630[4];
};
struct CmMotionOwner {unsigned flags94;unsigned char module4950_465,field2fc0,flags58,side1010;};
struct CmMotionProperties {
    unsigned char operated84,selected_auto_aim;float force_auto_aim_time100,end_speed850,fielda58;
};
struct CmMotionState {
    unsigned long long owner58;unsigned owner_epoch64;
    CmMotionOwner owner;
    unsigned char field46a;
    float field450,birth384;
    bool physics3d8_present;
    float physics_controls1c4[2],physics_vectors1cc[12];
    bool attached6b8_present;unsigned char attached_flag8;
    CmPropulsionState propulsion;
    CmBody body244;
};
struct CmMotionWorld {unsigned reference_epoch;unsigned char flag1da4;};
enum class CmMotionStatus {ok,operated_dependency};
struct CmMotionResult {CmMotionStatus status;unsigned char continued;};
// Exact ordinary/non-operated branch of 1414133b0..14141398d. `operated` is
// the loader key at 14141ac50..64, default false; all current CM options are
// audited separately. The operated angular-control branch is not
// silently approximated by this wrapper.
// Services implement the original child boundaries:
// refresh_owner(state) ==14023b4a0 when epoch differs;
// propulsion_141412180(state,body,elapsed,extra) fills the named force outputs;
// assist_1414282c0(state,dt,controls_out,acceleration_out) may mutate state;
// body_1414251a0(state,body,target,dt,flag) is the existing exact body engine;
// tail_14143df10(state,body244,age,dt) is called only after continued body motion.
template<class Services> inline CmMotionResult cm_motion_step(CmMotionState& state,CmBody& body,
        const CmMotionProperties& properties,const CmMotionWorld& world,
        float target,float dt,unsigned char flag,Services& services){
    if(((unsigned(state.owner58)&1u)|world.reference_epoch)!=state.owner_epoch64)services.refresh_owner(state);
    bool owner_present=(state.owner58&~1ull)!=0;
    if(owner_present && (properties.operated84&1))return {CmMotionStatus::operated_dependency,0};
    float extra=state.field46a==1?properties.fielda58:0.f;
    services.propulsion_141412180(state,body,target-body.time,extra);
    if(!owner_present || (state.owner.flags94&0x8001)!=0x8001 ||
       state.owner.module4950_465 || state.owner.field2fc0){
        if(state.physics3d8_present && (world.flag1da4 || !(state.field450>=0.f)) &&
           (properties.selected_auto_aim || properties.force_auto_aim_time100+state.birth384>target)){
            float controls[2]={0.f,0.f},acceleration[3]={0.f,0.f,0.f};
            services.assist_1414282c0(state,dt,controls,acceleration);
            state.physics_controls1c4[0]=controls[0];state.physics_controls1c4[1]=controls[1];
        }
        // The attached source's flag is read by the original here. For the
        // non-operated branch it does not alter subsequent body/cap/tail work.
    }
    body.immersion=0.f;
    unsigned char continued=services.body_1414251a0(state,body,target,dt,flag);
    if(continued){
        float cap=properties.end_speed850;
        if(magnitude(cap)>=0x1p-23f){
            float vx=body.velocity[0],vy=body.velocity[1],vz=body.velocity[2];
            float squared=vz*vz+(vy*vy+vx*vx);
            if(squared>cap*cap){
                float factor=cap/__builtin_sqrtf(squared);
                body.velocity[0]=factor*vx;body.velocity[1]=vy*factor;body.velocity[2]=vz*factor;
            }
        }
        services.tail_14143df10(state,state.body244,target-state.birth384,dt);
    }
    return {CmMotionStatus::ok,continued};
}
}
