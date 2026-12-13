#pragma once
#include "ir_scene_runtime.h"
#include "ir_scene_grid.h"
#include "radar_world_live.h"
namespace wt_sensor {
//The shared registry supplies real aircraft_scene_source/cm_source contexts.
//Only transient callback context is copied; no target signature fixture is
//injected. Each source signature receives this query's observer identity.
struct IrLiveSourceAdapter {
    IrSceneSource original;AircraftSceneSourceContext* aircraft;unsigned observer,dependency;
};
inline unsigned ir_live_source_status(void* pointer){
    auto& s=*static_cast<IrLiveSourceAdapter*>(pointer);
    if(s.dependency || !s.original.status || s.original.status(s.original.candidate.context))return 2;return 0;
}
inline CandidatePose ir_live_source_pose(void* pointer,float time){auto& s=*static_cast<IrLiveSourceAdapter*>(pointer);if(!s.original.candidate.pose){s.dependency=2;return {};}return s.original.candidate.pose(s.original.candidate.context,time);}
inline void ir_live_source_bounds(void* pointer,int part,float* out){auto& s=*static_cast<IrLiveSourceAdapter*>(pointer);if(!s.original.candidate.bounds){s.dependency=2;return;}s.original.candidate.bounds(s.original.candidate.context,part,out);}
inline void ir_live_source_extent(void* pointer,float* out){auto& s=*static_cast<IrLiveSourceAdapter*>(pointer);if(!s.original.candidate.extent_bounds){s.dependency=2;return;}s.original.candidate.extent_bounds(s.original.candidate.context,out);}
inline void ir_live_source_signature(void* pointer,CandidateSignatureRequest& request,Record& out){
    auto& s=*static_cast<IrLiveSourceAdapter*>(pointer);if(!s.original.candidate.signature){s.dependency=2;return;}
    unsigned saved=0;if(s.aircraft){saved=s.aircraft->observer_index;s.aircraft->observer_index=s.observer;}
    s.original.candidate.signature(s.original.candidate.context,request,out);
    if(s.aircraft)s.aircraft->observer_index=saved;
}
inline int ir_live_source_parts(void* pointer){auto& s=*static_cast<IrLiveSourceAdapter*>(pointer);if(!s.original.part_count){s.dependency=2;return 0;}return s.original.part_count(s.original.candidate.context);}
inline PartDirection ir_live_source_part(void* pointer,const float* origin,int part,float time){auto& s=*static_cast<IrLiveSourceAdapter*>(pointer);if(!s.original.part_direction){s.dependency=2;return {};}return s.original.part_direction(s.original.candidate.context,origin,part,time);}
inline int ir_live_source_identity(void* pointer){auto& s=*static_cast<IrLiveSourceAdapter*>(pointer);if(!s.original.identity){s.dependency=2;return -1;}return s.original.identity(s.original.candidate.context);}
inline IrSceneSource ir_live_source_interface(IrLiveSourceAdapter& s){return {{&s,ir_live_source_pose,ir_live_source_bounds,ir_live_source_extent,ir_live_source_signature},ir_live_source_parts,ir_live_source_part,ir_live_source_identity,ir_live_source_status};}
struct IrLiveWorldView {
    RadarLiveWorld* registry=nullptr;IrSceneGridContext grid{};
    const IrWorldSource* override_source=nullptr;
    IrLiveSourceAdapter* adapters=nullptr;
    unsigned arena_mark=0;bool query_active=false;
};
inline unsigned ir_live_reserve_optical(void* pointer,IrSceneGridContext& grid,unsigned capacity){
    auto& view=*static_cast<IrLiveWorldView*>(pointer);
    if(!view.registry || !view.registry->arena)return 2;
    grid.optical=static_cast<IrSceneSource*>(view.registry->arena->take(capacity,sizeof(IrSceneSource),alignof(IrSceneSource)));
    if(!grid.optical)return 2;grid.optical_capacity=capacity;return 0;
}
inline unsigned ir_live_enumerate(void* pointer,const IrSceneQuery& query,IrSceneSpan& span){
    auto& view=*static_cast<IrLiveWorldView*>(pointer);
    if(!view.registry || !view.registry->arena || view.query_active){view.grid.dependency=2;return 2;}
    view.query_active=true;view.arena_mark=view.registry->arena->used;view.adapters=nullptr;
    view.grid.grid=radar_live_grid_services(*view.registry);view.grid.grid.override_source=view.override_source;
    view.grid.selected={};view.grid.optical=nullptr;view.grid.optical_capacity=0;view.grid.storage_context=&view;view.grid.reserve_optical=ir_live_reserve_optical;
    unsigned result=ir_scene_grid_enumerate(&view.grid,query,span);span.release_required=true;span.token=&view;
    if(result)return result;
    unsigned count=span.count;
    if(count){
        view.adapters=static_cast<IrLiveSourceAdapter*>(view.registry->arena->take(count,sizeof(IrLiveSourceAdapter),alignof(IrLiveSourceAdapter)));
        if(!view.adapters){view.grid.dependency=2;return 2;}
        for(unsigned j=0;j<count;++j){
            auto* entry=view.registry->by_source(view.grid.selected.data[j].source_key);
            if(!entry){view.grid.dependency=2;return 2;}
            auto& adapter=view.adapters[j];adapter={view.grid.optical[j],entry->kind==RadarLiveKind::aircraft?entry->aircraft:nullptr,query.context_identity,0};
            view.grid.optical[j]=ir_live_source_interface(adapter);
        }
    }
    return 0;
}
inline void ir_live_release(void* pointer,IrSceneSpan& span){
    auto& view=*static_cast<IrLiveWorldView*>(pointer);
    if(view.query_active && view.registry && view.registry->arena)view.registry->arena->used=view.arena_mark;
    view.query_active=false;view.adapters=nullptr;view.grid.selected={};view.grid.optical=nullptr;view.grid.optical_capacity=0;span={};
}
inline bool ir_live_ray(void* pointer,const IrSceneRay& ray,float& distance,unsigned& identity){return ir_scene_grid_ray(&static_cast<IrLiveWorldView*>(pointer)->grid,ray,distance,identity);}
inline bool ir_live_visibility(void* pointer,const float* origin,const float* direction,float distance,unsigned mask,bool a,bool b,bool c){return ir_scene_grid_visibility(&static_cast<IrLiveWorldView*>(pointer)->grid,origin,direction,distance,mask,a,b,c);}
inline unsigned ir_live_status(void* pointer){
    auto& view=*static_cast<IrLiveWorldView*>(pointer);
    if(!view.registry || radar_live_status(view.registry))return 2;
    return ir_scene_grid_status(&view.grid);
}
//Set the concrete flat-ground environment supplied by the integration owner.
//Queries sharing the arena are serialized, like the native scene phase; every
//query returns its scratch allocation before the next observer runs.
inline void ir_live_bind_runtime(RadarLiveWorld& registry,IrLiveWorldView& view,
        const IrSceneBindings& environment,IrSeekerRuntime& runtime){
    view.registry=&registry;view.grid.environment=environment;
    runtime.world={&view,ir_live_enumerate,ir_live_release,ir_live_ray,ir_live_visibility,ir_live_status};
}
}
