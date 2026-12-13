#pragma once
#include "response_math.h"
namespace wt_sensor {
// 143c3fe00..143c4037c. Four 0x68-byte motor slots at loaded params +670.
// Each ordinary slot has start time, an unused word here, count and four
// duration/force/mass/rate/index records. Jet-table stages need their separate
// native environment/table service and are rejected, never treated as rockets.
struct ProjectileMotorStage {float duration,force,mass,vectoring_angle;int factor_index;};
struct ProjectileMotor {float start;unsigned reserved,count;ProjectileMotorStage stages[4];float tail[3];};
static_assert(sizeof(ProjectileMotor)==0x68,"Native motor slot");
struct ProjectileMotorResult {float force,mass,vectoring_angle;};
inline bool projectile_motor(const ProjectileMotor* motors,unsigned count,
                             const float* clocks,ProjectileMotorResult& result){
    if(count>4 || (count && (!motors || !clocks)))return false;
    for(unsigned m=0;m<count;++m){
        if(motors[m].count>4)return false;
        for(unsigned j=0;j<motors[m].count;++j)if(motors[m].stages[j].factor_index>=0)return false;
    }
    ProjectileMotorResult total{};
    for(unsigned m=0;m<count;++m){
        const auto& motor=motors[m];float age=clocks[m]-motor.start,previous=0.f;
        unsigned index=0;
        for(;index<motor.count;++index){
            float end=motor.stages[index].duration+previous;
            if(end>age)break;
            previous=end;
        }
        float mass=0.f,force=0.f,angle=0.f;
        for(unsigned j=0;j<index;++j)mass=mass+motor.stages[j].mass;
        if(index<motor.count){
            float elapsed=age-previous;
            if(elapsed>0.f){
                const auto& stage=motor.stages[index];force=stage.force;
                float fraction=magnitude(stage.duration)>4.e-19f?elapsed/stage.duration:0.f;
                mass=mass+fraction*stage.mass;angle=stage.vectoring_angle;
            }
        }
        // Native adds the new motor contribution as the first operand.
        total.force=force+total.force;total.mass=mass+total.mass;total.vectoring_angle=angle+total.vectoring_angle;
    }
    result=total;return true;
}
}
