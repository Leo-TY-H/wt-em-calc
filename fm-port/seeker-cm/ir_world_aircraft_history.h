#pragma once
#include "ir_world_aircraft_pose.h"
namespace wt_sensor {
//Aircraft constructor140dbb53c..140dbb57d reserves0x240 bytes: nine64-byte
//records, eight live entries and one end slot. The padding of each record is
//retained across insert/update, exactly as the native60-byte writes do.
struct IrAircraftPoseTimeline {
    IrAircraftPoseRecord records[9];unsigned first,end,count;float field4ef8[3];
};
inline IrAircraftPoseHistory ir_aircraft_history_view(const IrAircraftPoseTimeline& t){return {t.records,9,t.first,t.end,t.count};}
inline void ir_aircraft_history_initialize(IrAircraftPoseTimeline& t){__builtin_memset(&t,0,sizeof(t));}
struct IrAircraftHistoryPublish {
    double time,position[3];float velocity[3],quaternion[4];
    //The original separately copies one of these physics vectors to unit4ef8.
    //Their semantic names are intentionally not inferred from memory offsets.
    const double *physics8870,*physics15e0;unsigned physics_flags_a0bc;unsigned char physics8308;
};
//140decb20..140dece85. Discard timestamps before the oldest retained entry;
//replace exact timestamps; insert earlier corrections in order; drop oldest
//when capacity is exhausted. No sorting of already-retained records occurs.
inline unsigned ir_aircraft_history_publish(IrAircraftPoseTimeline& timeline,const IrAircraftHistoryPublish& q){
    if(timeline.first>=9 || timeline.end>=9 || timeline.count>8 ||
       (timeline.end+9-timeline.first)%9!=timeline.count)return 2;
    if(timeline.count && !(q.time>=timeline.records[timeline.first].time))return 0;
    const double* vector=((q.physics_flags_a0bc&0x1000000u) || q.physics8308)?q.physics15e0:q.physics8870;
    if(!vector)return 2;
    IrAircraftPoseTimeline work=timeline;auto next=[](unsigned i){return i==8?0:i+1;};auto previous=[](unsigned i){return i?i-1:8;};
    unsigned cursor=work.first;
    while(cursor!=work.end && q.time>work.records[cursor].time)cursor=next(cursor);
    bool equal=cursor!=work.end && !(q.time<work.records[cursor].time) && !(q.time>work.records[cursor].time);
    if(!equal){
        if(cursor==work.end){
            work.records[cursor].time=q.time;work.end=next(work.end);
            if(work.end==work.first)work.first=next(work.first);else ++work.count;
        }else{
            if(work.count==8){work.first=next(work.first);--work.count;}
            unsigned old_end=work.end;work.end=next(work.end);++work.count;
            for(unsigned at=old_end;at!=cursor;at=previous(at))work.records[at]=work.records[previous(at)];
            work.records[cursor].time=q.time;
        }
    }
    auto& record=work.records[cursor];__builtin_memcpy(record.position,q.position,24);__builtin_memcpy(record.velocity,q.velocity,12);__builtin_memcpy(record.quaternion,q.quaternion,16);
    for(unsigned j=0;j<3;++j)work.field4ef8[j]=float(vector[j]);timeline=work;return 0;
}
//140e0d704..140e0d782, locally simulated aircraft branch (unit byte58&6).
//The time is computed in FLOAT before widening; using double(tick)/48 changes
//the query schedule. dt is the game's exported physics step, not a fitted value.
inline IrAircraftHistoryPublish ir_aircraft_history_from_physics(int tick,float step,const double* position1558,
        const double* velocity15b0,const float* quaternion1570,const double* vector8870,const double* vector15e0,
        unsigned flags_a0bc,unsigned char flag8308){
    IrAircraftHistoryPublish q{};q.time=double(float(tick)*step);__builtin_memcpy(q.position,position1558,24);
    for(unsigned j=0;j<3;++j)q.velocity[j]=float(velocity15b0[j]);__builtin_memcpy(q.quaternion,quaternion1570,16);
    q.physics8870=vector8870;q.physics15e0=vector15e0;q.physics_flags_a0bc=flags_a0bc;q.physics8308=flag8308;return q;
}
}
