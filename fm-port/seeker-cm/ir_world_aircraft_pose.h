#pragma once
#include "ir_world_shell_pose.h"
namespace wt_sensor {
struct IrAircraftPoseRecord {
    double time,position[3];float velocity[3],quaternion[4];unsigned padding;
};
static_assert(sizeof(IrAircraftPoseRecord)==64,"Current aircraft pose history stride");
struct IrAircraftPoseHistory {
    const IrAircraftPoseRecord* records;unsigned capacity,first,end;unsigned long long count;
};
struct IrAircraftPoseResult {double position[3];float velocity[3],quaternion[4];};
struct IrAircraftCurrentPose {
    float position[3],matrix[9];unsigned flags90,flags94;
    const double* physics_velocity15b0;
    //The existing FM owns its game matrix-to-quaternion implementation. Its
    //native current counterpart is inlined140e4b7c8..140e4be63; a missing
    //binding must not be replaced by a textbook conversion.
    void* context;bool (*matrix_quaternion)(void*,const float*,float*);
};
//140e4b220..140e4bed8 via unit+50 virtual+88. Logical ring order is retained;
//the nearest pair is selected by linear traversal, including extrapolation
//before the first and after the last record. Float fraction is intentional:
//native divides doubles, rounds tofloat, widens it for position interpolation.
inline unsigned ir_aircraft_pose(const IrAircraftPoseHistory& h,const IrAircraftCurrentPose& current,
        double time,bool fused,IrAircraftPoseResult& output){
    IrAircraftPoseResult out{};
    if(!h.count){
        for(unsigned j=0;j<3;++j)out.position[j]=double(current.position[j]);
        if((~current.flags94&0x8001u)==0){
            if(!(current.flags90&0x10u)){
                if(!current.physics_velocity15b0)return 2;
                for(unsigned j=0;j<3;++j)out.velocity[j]=float(current.physics_velocity15b0[j]);
            }
        }else if((~current.flags94&0x18000u)==0)return 2; //Separate ground-unit velocity producer.
        if(!current.matrix_quaternion || !current.matrix_quaternion(current.context,current.matrix,out.quaternion))return 2;
        output=out;return 0;
    }
    if(!h.records || !h.capacity || h.count>h.capacity || h.first>=h.capacity || h.end>=h.capacity)return 2;
    if(h.count==1){
        const auto& one=h.records[h.first];__builtin_memcpy(out.position,one.position,24);__builtin_memcpy(out.velocity,one.velocity,12);__builtin_memcpy(out.quaternion,one.quaternion,16);output=out;return 0;
    }
    auto next=[&](unsigned i){return i+1==h.capacity?0:i+1;};
    auto previous=[&](unsigned i){return i?i-1:h.capacity-1;};
    unsigned cursor=h.first,upper;
    if(cursor!=h.end){
        unsigned steps=0;
        while(!(time<h.records[cursor].time)){
            cursor=next(cursor);if(cursor==h.end)break;if(++steps>=h.capacity)return 2;
        }
        if(cursor!=h.first)upper=cursor==h.end?previous(cursor):cursor;
        else upper=next(cursor);
    }else upper=next(cursor);
    const auto& a=h.records[previous(upper)];const auto& b=h.records[upper];double duration=b.time-a.time;
    double quotient=__builtin_fabs(duration)>3.99999987306209e-19?(time-a.time)/duration:0.;float fraction=float(quotient);double widened=double(fraction);
    for(unsigned j=0;j<3;++j){out.position[j]=(b.position[j]-a.position[j])*widened+a.position[j];out.velocity[j]=(b.velocity[j]-a.velocity[j])*fraction+a.velocity[j];}
    //Verified instruction-level equality of the two dot and norm reductions:
    //140e4b551..593 and6fb..725 use (w*w+z*z)+(y*y+x*x), like shell pose.
    if(!ir_shell_slerp(a.quaternion,b.quaternion,fraction,fused,out.quaternion))return 2;
    output=out;return 0;
}
//Source interface140fce150 explicitly widens query f32 to f64, then narrows
//only the returned position. Preserve the underlying provider's float outputs.
inline unsigned ir_aircraft_candidate_pose(const IrAircraftPoseHistory& history,const IrAircraftCurrentPose& current,
        float time,bool fused,CandidatePose& output){
    IrAircraftPoseResult result;if(ir_aircraft_pose(history,current,double(time),fused,result))return 2;
    CandidatePose out;for(unsigned j=0;j<3;++j)out.position[j]=float(result.position[j]);
    __builtin_memcpy(out.velocity,result.velocity,12);__builtin_memcpy(out.quaternion,result.quaternion,16);output=out;return 0;
}
}
