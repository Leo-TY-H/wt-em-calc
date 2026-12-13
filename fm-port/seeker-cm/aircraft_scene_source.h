#pragma once
#include "aircraft_auxiliary.h"
#include "aircraft_max_signature.h"
#include "ir_world_aircraft_geometry.h"
#include "ir_world_aircraft_pose.h"
#include "ir_scene.h"
namespace wt_sensor {
enum class AircraftSceneDependency:unsigned {none,configuration,pose,bounds,observation,weapon,auxiliary,signature};
struct AircraftSignatureWeapon {bool present;unsigned char external4c8,disabled2c2;float rcs4bc;};
struct AircraftSceneSourceContext {
    const AircraftSignatureState* fm;
    const AircraftSignatureGlobals* globals;
    const AircraftUnitSignatureState* unit;
    const AircraftUnitSignatureGlobals* unit_globals;
    const IrAircraftGeometry* geometry;
    IrAircraftPoseHistory history;IrAircraftCurrentPose current_pose;bool fused;
    EngineObservationWorld observation_world;bool observation_bound;
    EngineObservation raw;const short* synchronized_omega;const unsigned char* synchronized_afterburner;
    void* lock_context;void (*lock_registry)(void*);void (*unlock_registry)(void*);
    unsigned observer_index;int entity_id;
    unsigned flags94;float position_ycfc;const float* physics_surface6afc;
    const AircraftSignatureWeapon* weapons;bool weapons_bound;
    AircraftAuxiliaryList auxiliary[2];AircraftSpecialSignature special;
    AircraftSceneDependency dependency=AircraftSceneDependency::none;
};
inline CandidatePose aircraft_scene_pose(void* pointer,float time){
    auto& s=*static_cast<AircraftSceneSourceContext*>(pointer);CandidatePose out{};
    if(s.dependency!=AircraftSceneDependency::none)return out;
    if(ir_aircraft_candidate_pose(s.history,s.current_pose,time,s.fused,out))s.dependency=AircraftSceneDependency::pose;
    return out;
}
inline void aircraft_scene_bounds(void* pointer,int part,float* out){
    auto& s=*static_cast<AircraftSceneSourceContext*>(pointer);
    if(!s.geometry || ir_aircraft_bounds(*s.geometry,part,out))s.dependency=AircraftSceneDependency::bounds;
}
inline void aircraft_scene_extent(void* pointer,float* out){
    auto& s=*static_cast<AircraftSceneSourceContext*>(pointer);
    if(!s.geometry){s.dependency=AircraftSceneDependency::bounds;return;}ir_aircraft_extent(*s.geometry,out);
}
struct AircraftSceneSignatureServices {
    AircraftSceneSourceContext& source;
    void lock(){source.lock_registry(source.lock_context);}
    void unlock(){source.unlock_registry(source.lock_context);}
    bool observation(unsigned observer,EngineObservation& out){
        if(!source.observation_bound || !source.fm){source.dependency=AircraftSceneDependency::observation;return false;}
        auto world=source.observation_world;world.viewer_index=observer;
        if(world.network_present && !(world.unit_flag58&6) && source.fm->engine_count &&
           (!source.synchronized_omega || !source.synchronized_afterburner))return false;
        if(world.lock_present && !(world.lock_flags&1) && (!source.lock_registry || !source.unlock_registry))return false;
        if(world.unit_count && !world.units)return false;
        return observe_engines(source.raw,source.synchronized_omega,source.synchronized_afterburner,source.fm->engine_count,world,out,*this);
    }
    bool bounds(int part,float* out){return source.geometry && !ir_aircraft_bounds(*source.geometry,part,out);}
    bool body_signature(const float* aspect,const EngineObservation& observed,const float* origin,CandidateSignatureRequest& request,Record& out){
        if(!source.fm || !source.globals || !source.geometry || source.fm->engine_count>16)return false;
        AircraftSignatureState state=*source.fm;AircraftEngine engines[16];
        if(state.engine_count && !state.engines)return false;
        for(unsigned j=0;j<state.engine_count;++j){engines[j]=state.engines[j];engines[j].omega=observed.omega[j];engines[j].afterburner=observed.afterburner[j]!=0;}
        state.engines=engines;AircraftSignatureQuery q{};q.family=request.family;q.mask=request.mask;q.scale=request.source_scale;
        // Core RCX box is the cached unit+228 box; query origin comes from the
        // preceding virtual bounds(-1) call, which can include native offsets.
        __builtin_memcpy(q.bounds,source.geometry->cached_bounds228,24);__builtin_memcpy(q.aspect,aspect,48);
        __builtin_memcpy(q.incoming,request.incoming,12);__builtin_memcpy(q.origin,origin,12);
        __builtin_memcpy(q.extents,request.projected,12);__builtin_memcpy(q.look,request.frame_direction,12);
        q.cosine=request.cosine;q.distance=request.distance;AircraftSignatureRecord record;
        if(aircraft_signature(state,*source.globals,q,record)!=AircraftSignatureResult::ok)return false;
        __builtin_memcpy(out.bytes,&record,60);return true;
    }
    bool weapon_present(unsigned j){
        if(!source.weapons_bound || !source.weapons){source.dependency=AircraftSceneDependency::weapon;return false;}
        return source.weapons[j].present;
    }
    bool weapon_flag158(unsigned j){return source.weapons[j].external4c8!=0;}
    bool weapon_rcs258(unsigned j,float aspect,float scale,float& out){
        const auto& w=source.weapons[j];out=0.f;
        if(!w.disabled2c2 && w.external4c8==1)out=(scale*aspect)*w.rcs4bc;
        return true;
    }
    bool auxiliary_signature(unsigned j,CandidateSignatureRequest& request,Record& out){
        if(j<2)return aircraft_auxiliary_signature(source.auxiliary[j],j?0x12u:0x94u,request,out);
        return aircraft_special_signature(source.special,*source.unit_globals,request,out);
    }
};
inline void aircraft_scene_signature(void* pointer,CandidateSignatureRequest& request,Record& output){
    auto& s=*static_cast<AircraftSceneSourceContext*>(pointer);
    if(s.dependency!=AircraftSceneDependency::none)return;
    if(!s.unit || !s.unit_globals){s.dependency=AircraftSceneDependency::configuration;return;}
    AircraftSceneSignatureServices services{s};Record result;
    if(aircraft_unit_signature(*s.unit,*s.unit_globals,s.observer_index,request,result,services)!=AircraftSourceResult::ok){
        if(s.dependency==AircraftSceneDependency::none)s.dependency=AircraftSceneDependency::signature;return;
    }
    if(s.dependency==AircraftSceneDependency::none)output=result;
}
inline int aircraft_scene_part_count(void* pointer){auto& s=*static_cast<AircraftSceneSourceContext*>(pointer);
    if(!s.geometry){s.dependency=AircraftSceneDependency::bounds;return 0;}return int(ir_aircraft_part_count(*s.geometry));}
inline PartDirection aircraft_scene_part_direction(void* pointer,const float* origin,int part,float time){
    auto& s=*static_cast<AircraftSceneSourceContext*>(pointer);auto pose=aircraft_scene_pose(pointer,time);float bounds[6];aircraft_scene_bounds(pointer,part,bounds);
    if(s.dependency!=AircraftSceneDependency::none)return {};return ir_aircraft_part_direction(origin,pose,bounds);
}
inline int aircraft_scene_identity(void* pointer){return static_cast<AircraftSceneSourceContext*>(pointer)->entity_id;}
inline unsigned aircraft_scene_source_status(void* pointer){return unsigned(static_cast<AircraftSceneSourceContext*>(pointer)->dependency);}
//140fce420. This is the source's reported surface height, not a terrain ray.
inline bool aircraft_scene_surface_height(AircraftSceneSourceContext& s,float& out){
    if((s.flags94&0x8001u)==0x8001u){
        if(!s.physics_surface6afc){s.dependency=AircraftSceneDependency::configuration;return false;}
        out=*s.physics_surface6afc;return true;
    }
    if(!s.geometry){s.dependency=AircraftSceneDependency::bounds;return false;}
    out=(s.geometry->cached_bounds228[1]-s.geometry->cached_bounds228[4])*.5f+s.position_ycfc;return true;
}
//140e5bf80 and140fe1c10. Signature maximum preserves its own fire gate,
//no division by unit+1be0, and its own auxiliary aggregation order.
inline bool aircraft_scene_maximum(AircraftSceneSourceContext& s,unsigned family,unsigned mask,float scale,float& output){
    if(!s.unit || !s.unit_globals || !s.fm || !s.globals){s.dependency=AircraftSceneDependency::configuration;return false;}
    const auto& p=*s.unit;const auto& g=*s.unit_globals;float result=0.f;AircraftSceneSignatureServices services{s};
    if((0x5au>>(family&31))&1){
        float aspect[12];__builtin_memcpy(aspect,p.aspect,48);for(unsigned j=1;j<=6;++j)aspect[j]=aspect[j]*p.field5b38;
        EngineObservation observed;if(!services.observation(0xffffffffu,observed))return false;
        auto state=*s.fm;AircraftEngine engines[16];
        if(state.engine_count>16 || (state.engine_count && !state.engines))return false;
        for(unsigned j=0;j<state.engine_count;++j){engines[j]=state.engines[j];engines[j].omega=observed.omega[j];engines[j].afterburner=observed.afterburner[j]!=0;}
        state.engines=engines;
        if(aircraft_max_signature(state,*s.globals,family,mask,scale,aspect,result)!=AircraftSignatureResult::ok)return false;
        if(family==1 && (mask&g.body_radar_mask)){
            float sum=0.f,hidden=0.f;
            if(p.weapons_present){
                if(p.bay_flag7da7==1){int value=aircraft_source_trunc(p.bay_fraction2b64*255.f);if(value<0)value=0;if(value>255)value=255;hidden=float(value)*.003921568859368563f;}
                float gain=smax(smax(g.weapon_aspect[0],g.weapon_aspect[1]),g.weapon_aspect[2]);
                for(unsigned j=0;j<p.weapon_count;++j){if(!services.weapon_present(j))continue;
                    float weight=services.weapon_flag158(j)?1.f:hidden;if(!(weight>0.f))continue;float value;
                    if(!services.weapon_rcs258(j,gain,scale,value))return false;sum=sum+value*weight;
                }
            }
            result=result+sum;
        }
        float special=0.f;
        if(family==4){
            if(!s.special.bound)return false;
            if(s.special.enabled5360){bool active=!s.special.bone_count24a8;
                if(s.special.bone_count24a8 && !s.special.bones2498)return false;
                for(unsigned j=0;j<s.special.bone_count24a8 && !active;++j){unsigned part=s.special.bones2498[j].part;
                    if(part==0xffffffffu)active=true;
                    else if(part<192){if(!s.special.active_parts1860)return false;active=(s.special.active_parts1860[part/64]>>(part&63)&1)!=0;}
                }
                if(active)special=s.special.maximum2460;
            }
        }
        result=result+special;
        if(p.field1be8==1){float extra=0.f;
            auto fire=[&](float multiplier,float& value){
                float amount=aircraft_source_sum(p.samples53e4,p.count4fa0,3);
                float capacity=aircraft_source_sum(p.samples5148,p.count4fa0,7);
                float base=smin(g.fire_cap070*capacity,amount),power;
                if(base==0.f)power=0.f;else if(!game_power(base,.6700000166893005f,power,g.fused))return false;
                value=power*multiplier;return true;
            };
            if(family==4){
                if((mask&g.engine_ir_mask) && !fire(g.engine_fire_brightness0cc,extra))return false;
                if(mask&g.body_ir_mask){float value;if(!fire(g.fire_brightness074,value))return false;extra=extra+value;}
            }else if(family==3 && (mask&g.visual_mask)){if(!fire(g.fire_brightness074,extra))return false;}
            result=result+extra;
        }
    }
    float sums[2]{};
    if(p.fieldf90<2 && (p.entity88 || p.kind8c==13) && !(p.flags90&0x1000014u)){
        for(unsigned j=0;j<2;++j)if((j?0x12u:0x94u)>>(family&31)&1){const auto& list=s.auxiliary[j];
            if(!list.bound || (list.count && !list.sources))return false;
            for(unsigned k=0;k<list.count;++k){const auto& source=list.sources[k];float value;
                if(!source.maximum || !source.maximum(source.context,family,mask,scale,value))return false;
                sums[j]=sums[j]+value;
            }
        }
    }
    if(s.dependency!=AircraftSceneDependency::none)return false;
    output=(sums[1]+sums[0])+result;return true;
}
inline IrSceneSource aircraft_scene_source_interface(AircraftSceneSourceContext& s){
    return {{&s,aircraft_scene_pose,aircraft_scene_bounds,aircraft_scene_extent,aircraft_scene_signature},
            aircraft_scene_part_count,aircraft_scene_part_direction,aircraft_scene_identity,aircraft_scene_source_status};
}
}
