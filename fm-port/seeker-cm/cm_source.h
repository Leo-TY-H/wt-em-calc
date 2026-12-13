#pragma once
#include "cm_motion.h"
#include "rocket_signature.h"
#include "projectile_motor.h"
#include "ir_world_shell_pose.h"
#include "ir_scene.h"
#include "ir_world_sources.h"
namespace wt_sensor {
enum class CmSourceDependency:unsigned {none,body,signature,motor,thermal,pose,attachment,radar_cache,part,surface};
struct CmSourceSurfaceCache {unsigned char flag34;float position38[3],height44;};
struct CmSourceGlobals {
    Query common; // Only global fields are used; query-local fields are rebuilt.
    unsigned engine_mask;float engine_multiplier;bool fused;
    bool thermal_ready;ThermalSettings thermal;
    const ThermalRow* thermal_rows;unsigned thermal_count;
};
struct CmSourceContext {
    const CmBody* previous1c8;const CmBody* current244;const CmBody* visual2c0;
    int entity_id48;float caliber150,length180;
    unsigned kind4c;unsigned char side68,activation149,activation14a;
    float elapsed710,arming378;bool properties_present;
    float common_lifetime110,common_arm_time114;
    const unsigned char* signature_properties;
    const ProjectileMotor* motors;unsigned motor_count;
    RocketSignatureState runtime;
    const CmSourceGlobals* globals;
    bool radar_cache_ready;
    CmSourceSurfaceCache surface_cache;
    void* surface_context;
    // The native request's +10 is a separate auxiliary output-vector pointer.
    // It is represented by the final float* argument, not a native address in
    // a WASM packet; it is not the primary terrain normal at request+0..8.
    bool (*surface_query_140fba170)(void*,const float*,const unsigned char*,float&,float*);
    void* attached_context;
    Result (*attached)(void*,const CandidateSignatureRequest&,const Query&,float,Record&);
    CmSourceDependency dependency=CmSourceDependency::none;
};
struct CmSourceSignatureServices {
    CmSourceContext& source;const CandidateSignatureRequest& request;
    Result common(const unsigned char* properties,const Query& query,Record& record){
        if(query.family==1 && !source.radar_cache_ready &&
           ((signature_word(properties+0x334)|query.radar_mask)&query.mask)){
            source.dependency=CmSourceDependency::radar_cache;return invalid;
        }
        const auto& globals=*source.globals;
        if(globals.thermal_ready){
            ThermalSettings settings=globals.thermal;settings.height=source.current244->position[1];
            return globals.fused?signature_thermal_avx(properties,query,settings,globals.thermal_rows,globals.thermal_count,record):
                                 signature_thermal_sse(properties,query,settings,globals.thermal_rows,globals.thermal_count,record);
        }
        Result status=signature(properties,query,record);
        if(status==thermal_dependency)source.dependency=CmSourceDependency::thermal;
        return status;
    }
    bool motor_force(float& force){
        ProjectileMotorResult result;
        if(!projectile_motor(source.motors,source.motor_count,source.current244->clocks,result)){
            source.dependency=CmSourceDependency::motor;return false;
        }
        force=result.force;return true;
    }
    Result motor_signature(const unsigned char* properties,const Query& query,Record& record){
        return rocket_motor_signature(properties,query,source.globals->engine_mask,source.globals->engine_multiplier,record,*this);
    }
    Result attached_signature(const Query& query,float time,Record& record){
        if(!source.attached){source.dependency=CmSourceDependency::attachment;return invalid;}
        Result status=source.attached(source.attached_context,request,query,time,record);
        if(status!=ok)source.dependency=CmSourceDependency::attachment;
        return status;
    }
};
inline CandidatePose cm_source_pose(void* pointer,float time){
    auto& source=*static_cast<CmSourceContext*>(pointer);CandidatePose result{};
    if(source.dependency!=CmSourceDependency::none)return result;
    if(!source.previous1c8 || !source.current244 || !source.globals){source.dependency=CmSourceDependency::body;return result;}
    IrShellFrame previous,current;__builtin_memcpy(&previous,source.previous1c8,56);__builtin_memcpy(&current,source.current244,56);
    if(!ir_shell_pose(previous,current,time,source.globals->fused,result))source.dependency=CmSourceDependency::pose;
    return result;
}
inline void cm_source_bounds(void*,int,float* bounds){ir_shell_bounds(bounds);}
inline void cm_source_extent(void* pointer,float* bounds){
    auto& source=*static_cast<CmSourceContext*>(pointer);ir_shell_extent_bounds(source.caliber150,source.length180,bounds);
}
// Source interface14141d0d0 -> Rocket virtual+1601414158e0. The source-scale
// argument is forwarded unchanged (ordinary optical_candidate initializes it
// to zero); no guessed unit scale is substituted. Native projected/bearing/
// cosine arguments are ignored here and request.projected is never modified.
inline void cm_source_signature(void* pointer,CandidateSignatureRequest& request,Record& output){
    auto& source=*static_cast<CmSourceContext*>(pointer);
    if(source.dependency!=CmSourceDependency::none)return;
    if(!source.current244 || !source.globals){source.dependency=CmSourceDependency::body;return;}
    if(!source.signature_properties){source.dependency=CmSourceDependency::signature;return;}
    Query query=source.globals->common;query.family=request.family;query.mask=request.mask;query.source_scale=request.source_scale;
    for(unsigned j=0;j<3;++j){query.incoming[j]=request.incoming[j];query.velocity[j]=source.current244->velocity[j];}
    query.geometry[0]=source.caliber150;query.geometry[1]=source.length180;
    CmSourceSignatureServices services{source,request};Record record;
    Result result=rocket_signature(source.signature_properties,query,request.end,source.runtime,record,services);
    if(result!=ok){if(source.dependency==CmSourceDependency::none)source.dependency=CmSourceDependency::signature;return;}
    output=record;
}
inline int cm_source_part_count(void*){return 0;} //1400ec570
inline PartDirection cm_source_part_direction(void* pointer,const float*,int,float){
    // Native part count is zero. Reaching this service is a broken scene
    // contract, not an invented emitter/airframe part.
    static_cast<CmSourceContext*>(pointer)->dependency=CmSourceDependency::part;return {};
}
inline int cm_source_identity(void* pointer){return static_cast<CmSourceContext*>(pointer)->entity_id48;}
inline int cm_source_side68(const CmSourceContext& source){signed char side;__builtin_memcpy(&side,&source.side68,1);return int(side);} //14141d160
inline unsigned cm_source_status(void* pointer){return unsigned(static_cast<CmSourceContext*>(pointer)->dependency);}
inline IrSceneSource cm_source_interface(CmSourceContext& source){
    return {{&source,cm_source_pose,cm_source_bounds,cm_source_extent,cm_source_signature},
            cm_source_part_count,cm_source_part_direction,cm_source_identity,cm_source_status};
}
// Metadata for1405fe590/1405fe400. Keep common `lifeTime` (+110, default300)
//distinct from Rocket `timeLife` and the expiry lifetime at entity+75c.
inline IrWorldProjectile cm_source_projectile(const CmSourceContext& source,
        unsigned long long actor_key,unsigned long long source_key){
    return {actor_key,source_key,unsigned(source.entity_id48),source.kind4c,source.activation149,source.activation14a,
            source.elapsed710,source.length180,source.caliber150,source.runtime.cloud_radius,source.arming378};
}
inline unsigned cm_source_properties(const CmSourceContext& source,IrWorldProjectileProperties& properties){
    properties={source.properties_present,source.common_lifetime110,source.common_arm_time114};return 0;
}
inline unsigned cm_source_special(const CmSourceContext&,bool& special){special=false;return 0;} //1400ec570
inline unsigned cm_source_distance(const CmSourceContext& source,float& distance){
    if(!source.current244)return 2;distance=source.current244->distance;return 0; //1413d4410
}
// Source virtual+68, complete14141d780..14141d89c. Surface cache depends on the
// visual POSITION, a meaningful written interpolation output. It never reads
// visual seed/random/water/density/padding left untouched by143459340.
inline unsigned cm_source_surface_height(CmSourceContext& source,float& height){
    if(source.dependency!=CmSourceDependency::none)return 2;
    if(!source.visual2c0){source.dependency=CmSourceDependency::body;return 2;}
    const float* position=source.visual2c0->position;auto& cache=source.surface_cache;
    if(cache.flag34==1){
        float dz=cache.position38[2]-position[2],dy=cache.position38[1]-position[1],dx=cache.position38[0]-position[0];
        float distance=(dz*dz+dy*dy)+dx*dx,limit=source.length180*source.length180;
        if(!(distance>limit)){height=cache.height44;return 0;} //UCOMISS/JBE includes unordered.
    }
    __builtin_memcpy(cache.position38,position,12);
    if(!source.surface_query_140fba170){source.dependency=CmSourceDependency::surface;return 2;}
    unsigned char request[60]{};unsigned word=0xffffffffu;
    __builtin_memcpy(request+12,&word,4);__builtin_memcpy(request+40,&word,4);
    word=0x44fa0000u;__builtin_memcpy(request+44,&word,4); //2000, literal14141d83c
    word=0xbf800000u;__builtin_memcpy(request+48,&word,4);
    word=0x40800000u;__builtin_memcpy(request+52,&word,4);
    word=0x100u;__builtin_memcpy(request+56,&word,4);
    float result,auxiliary_vector[3];
    if(!source.surface_query_140fba170(source.surface_context,position,request,result,auxiliary_vector)){source.dependency=CmSourceDependency::surface;return 2;}
    cache.height44=result;cache.flag34=1;height=result;return 0;
}
}
