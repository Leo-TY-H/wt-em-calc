#pragma once
#include "flat_world_terrain.h"
#include "ir_scene.h"
#include "radar_world_live.h"
#include "cm_record_body.h"
namespace wt_sensor {
enum class FlatWorldDependency:unsigned {none,scene_scope,terrain,cache,source};
struct FlatWorldScope {
    // Authoritative scene construction plus the current native class gates:
    // no level renderinstances/trees/water/ground actors, only supported air
    // actors and ordinary CM; their smokeShell/explosionSmoke flags are zero.
    // These are not replacements for unknown producer results.
    bool empty_level_objects=false,no_water=false,air_actor_grid_excluded=false;
    bool no_sensor_blockers=false;
};
struct FlatWorldContext {
    FlatTerrainContext* terrain=nullptr;
    FlatWorldScope scope{};
    void* tile_context=nullptr;
    // Infinite-world storage policy supplies a native flat heightfield tile
    // covering the complete query. It changes storage, never height samples.
    bool (*cover)(void*,const float*,const float*,FlatTerrainContext&)=nullptr;
    bool ray_disabled=false;
    FlatWorldDependency dependency=FlatWorldDependency::none;
    unsigned long long ray_queries=0,height_queries=0,terrain_instructions=0;
};
inline bool flat_world_tile(FlatWorldContext& w,const float* first,const float* last){
    if(!w.terrain){w.dependency=FlatWorldDependency::terrain;return false;}
    auto covers=[&](){const auto& g=w.terrain->geometry;
        return w.terrain->bound && first[0]>=g.bounds_xz[0] && first[0]<=g.bounds_xz[2] &&
            first[2]>=g.bounds_xz[1] && first[2]<=g.bounds_xz[3] &&
            last[0]>=g.bounds_xz[0] && last[0]<=g.bounds_xz[2] && last[2]>=g.bounds_xz[1] && last[2]<=g.bounds_xz[3];};
    //A recorded fixed-grid encoding derives the tile for every query. Reusing
    //an arbitrary prior tile would make native float geometry depend on query
    //history; the cover service itself may reuse an identical derived tile.
    if(w.cover){if(w.cover(w.tile_context,first,last,*w.terrain) && covers())return true;}
    else if(covers())return true;
    w.dependency=FlatWorldDependency::terrain;return false;
}
//1413d97b0 under the declared flat/void scene. Native scalar gates and their
//write footprint precede the exact heightfield kernel. The sensor call disables
//the projectile-sweep arm: callerSP+90=0 at1413d9900; childSP+1e0 reads it.
//Actor tracing queries manager+a0, while ordinary aircraft are bound to+98.
inline bool flat_world_ray(FlatWorldContext& w,const IrSceneSource* source,const float* origin,
        const float* direction,float maximum,float minimum,float tree_scale,float& distance,unsigned& secondary,bool& clear){
    ++w.ray_queries;
    if(w.ray_disabled || !(maximum>5.f)){clear=true;return true;} //146ca4e28; UCOMISS/JBE
    if(!(maximum<=300000.f)){clear=false;return true;} //1472e65c0
    float square=(origin[2]*origin[2]+origin[1]*origin[1])+origin[0]*origin[0];
    if(square>89999998976.f){clear=true;return true;} //1472c70fc
    if(!w.scope.empty_level_objects || !w.scope.no_water || !w.scope.air_actor_grid_excluded){w.dependency=FlatWorldDependency::scene_scope;return false;}
    //Native still asks for the target ID before constructing its exclusion list.
    if(source){if(!source->identity || !source->status){w.dependency=FlatWorldDependency::source;return false;}
        (void)source->identity(source->candidate.context);
        if(source->status(source->candidate.context)){w.dependency=FlatWorldDependency::source;return false;}}
    distance=maximum+(-5.f); //1472ab0a8
    //No level solids or eligible ground actors; preserve the separate clamp
    //before the later renderinstance/terrain calls, exactly1413d9958..9964.
    distance=smin(distance,99999.f); //1472bbd20
    float end[3];for(unsigned j=0;j<3;++j)end[j]=direction[j]*distance+origin[j];
    if(!flat_world_tile(w,origin,end))return false;
    float normal[3]{};bool hit=false;
    if(!flat_terrain_ray(w.terrain,origin,direction,distance,normal,true,hit)){w.dependency=FlatWorldDependency::terrain;return false;}
    w.terrain_instructions+=w.terrain->last_instructions;
    //No trees:1434951f0's empty-input result cannot veto a clear ray. The
    //native callers initialize the secondary attenuation output to zero.
    (void)minimum;(void)tree_scale;(void)secondary;clear=!hit;return true;
}
inline bool flat_world_ir_ray(void* pointer,const IrSceneRay& q,float& distance,unsigned& secondary){
    auto& w=*static_cast<FlatWorldContext*>(pointer);bool clear=false;
    return flat_world_ray(w,q.source,q.origin,q.direction,q.maximum,q.minimum,q.scale,distance,secondary,clear) && clear;
}
inline bool flat_world_ir_veto(void* pointer,const float*,const float*,float,unsigned,bool,bool,bool){
    auto& w=*static_cast<FlatWorldContext*>(pointer);
    //1405f4770's timed-sphere registry is empty by scene/type/CM effect proof,
    //not because a water query or an unbound service happened to fail.
    if(!w.scope.no_sensor_blockers){w.dependency=FlatWorldDependency::scene_scope;return true;}return false;
}
inline unsigned flat_world_status(void* pointer){return static_cast<FlatWorldContext*>(pointer)->dependency==FlatWorldDependency::none?0:2;}
inline IrSceneBindings flat_world_ir_environment(FlatWorldContext& w){return {&w,nullptr,nullptr,flat_world_ir_ray,flat_world_ir_veto,flat_world_status};}
inline bool flat_world_water(void* pointer,const float*,bool& present,float&){
    auto& w=*static_cast<FlatWorldContext*>(pointer);if(!w.scope.no_water){w.dependency=FlatWorldDependency::scene_scope;return false;}
    present=false;return true; //14348cf60: absent water object, outputheight untouched.
}
inline bool flat_world_radar_veto(void* pointer,const float*,const float*,float,unsigned,bool& veto){
    auto& w=*static_cast<FlatWorldContext*>(pointer);if(!w.scope.no_sensor_blockers){w.dependency=FlatWorldDependency::scene_scope;return false;}veto=false;return true;
}
inline bool flat_world_radar_ray(void* pointer,const IrWorldSource& source,unsigned index,const float* origin,
        const float* direction,float length,float tree_scale,float now,float& first,float& second,unsigned char& clear){
    auto& w=*static_cast<FlatWorldContext*>(pointer);
    if(!source.optical){w.dependency=FlatWorldDependency::source;return false;}
    //All three missile-observer arms write NULL aggregate+178 at1441567a3,
    //144156e2c,1441574d2; it reaches sourcequery+168 and14413ffb0 RCX.
    //Therefore the direct ray arm is required even with global cache enabled.
    //Do not introduce a per-missile cache or pretend the global is disabled.
    unsigned secondary;__builtin_memcpy(&secondary,&second,4);bool result=false;
    if(!flat_world_ray(w,source.optical,origin,direction,length,0.f,tree_scale,first,secondary,result))return false;
    __builtin_memcpy(&second,&secondary,4);clear=result;(void)index;(void)now;return true;
}
//Observable140fba170 boundary for the native CM query in this scene. Terrain
//is present everywhere; both native terrain paths return the flat sample. The
//separate request+10 vector is zero for no object/water, not the primary normal.
inline bool flat_world_cm_surface(void* pointer,const float* position,const unsigned char*,float& height,float* auxiliary){
    auto& w=*static_cast<FlatWorldContext*>(pointer);++w.height_queries;
    if(!w.scope.empty_level_objects || !w.scope.no_water || !w.scope.air_actor_grid_excluded){w.dependency=FlatWorldDependency::scene_scope;return false;}
    if(!flat_world_tile(w,position,position))return false;float normal[3]{};bool present=false;
    if(!flat_terrain_height(w.terrain,position[0],position[2],height,normal,present) || !present){w.dependency=FlatWorldDependency::terrain;return false;}
    w.terrain_instructions+=w.terrain->last_instructions;
    if(auxiliary)__builtin_memset(auxiliary,0,12);return true;
}
//140fba740 is a DIFFERENT query: level-object/water height around a launch,
//not terrain. Empty objects and no water leave its native sentinel and flag0.
inline bool flat_world_cm_launch_surface(FlatWorldContext& w,CmRecordSurface& surface){
    if(!w.scope.empty_level_objects || !w.scope.no_water){w.dependency=FlatWorldDependency::scene_scope;return false;}
    surface.height=fvalue(0xd01502f9u);surface.offset478=0.f;surface.flag=0;return true; //1472c82a0; sea-level scene offset.
}
}
