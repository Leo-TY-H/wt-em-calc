#pragma once
#include "ir_scene_runtime.h"
namespace wt_sensor {
// Scenario scheduling, not an additional game seeker rule. The provided step
// is the existing native48Hz step. All commands/updates below call recovered
// native logic; no ready state or acquisition duration is assigned here.
struct IrPrelaunchPrerollPlan {float step,begin;unsigned ticks;};
struct IrPrelaunchPrerollResult {
    unsigned ticks=0,warm_transition_tick=0,first_tracking_tick=0,final_phase=0;
    float begin=0.f,end=0.f,warm_transition_time=0.f,first_tracking_time=0.f;
};
inline unsigned ir_prelaunch_preroll_plan(const unsigned char* flight,float step,unsigned maximum_ticks,
        IrPrelaunchPrerollPlan& output){
    if(!flight || !(step>0.f) || !maximum_ticks)return 2;
    float warm=image_float(flight,0x24);
    if(!(warm>=0.f) || !(warm/step<float(maximum_ticks)))return 2;
    unsigned ticks=unsigned(warm/step)+1;
    while(float(ticks)*step<=warm){if(ticks==maximum_ticks)return 2;++ticks;}
    if(ticks>maximum_ticks)return 2;
    output={step,(-float(ticks))*step,ticks};return 0;
}
// prepare supplies the existing initial launcher snapshot, designation records
// and provider state for each timestamp. It may publish a deliberately static
// initial scene or an explicitly supplied prehistory; it must not advance the
// baseline FM/missile clocks accidentally. The root tick transaction owns any
// mutable world cache or seed, exactly as for a normal seeker query.
struct IrPrelaunchPrerollServices {
    void* context;
    unsigned (*prepare)(void*,float previous_time,float time,IrPrelaunchContext&);
};
inline unsigned ir_prelaunch_preroll(const unsigned char* flight,unsigned flight_bytes,
        unsigned long long flight_identity,IrPrelaunchState& state,const IrPrelaunchPrerollPlan& plan,
        const IrPrelaunchCommandSettings& commands,const IrPrelaunchSettings& settings,
        const IrPrelaunchServices& services,const IrPrelaunchPrerollServices& schedule,
        IrPrelaunchPrerollResult& result){
    if(!schedule.prepare || !plan.ticks || !(plan.step>0.f))return 2;
    IrPrelaunchState work=state;unsigned status=ir_prelaunch_factory(flight,flight_bytes,flight_identity,work);if(status)return status;
    IrPrelaunchContext context{};if(schedule.prepare(schedule.context,plan.begin,plan.begin,context))return 2;
    // The explicit enable callback is a native launcher command. Its source
    // data and quaternion are supplied; it does not skip warmup or create lock.
    context.flight.old_body[13]=context.flight.body[13]=plan.begin;
    if(ir_prelaunch_set_enabled(flight,flight+work.property_offset,work,true,context.flight.body,
            context.flight.designations,context.flight.designation_count,commands))return 2;
    IrPrelaunchPrerollResult out{};out.begin=plan.begin;
    for(unsigned i=1;i<=plan.ticks;++i){
        float previous=(-float(plan.ticks-(i-1)))*plan.step;
        float time=i==plan.ticks?0.f:(-float(plan.ticks-i))*plan.step;
        if(schedule.prepare(schedule.context,previous,time,context))return 2;
        context.flight.old_body[13]=previous;context.flight.body[13]=time;
        unsigned before=image_word(work.bytes,0x58);
        if(ir_manager_prelaunch(flight,work,context,settings,services))return 2;
        unsigned after=image_word(work.bytes,0x58);
        if(!out.warm_transition_tick && before==0x20 && after!=0x20){out.warm_transition_tick=i;out.warm_transition_time=time;}
        if(!out.first_tracking_tick && after==0x40){out.first_tracking_tick=i;out.first_tracking_time=time;}
        out.ticks=i;out.end=time;
    }
    out.final_phase=image_word(work.bytes,0x3c);state=work;result=out;return 0;
}
}
