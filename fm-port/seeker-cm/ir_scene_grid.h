#pragma once
#include "ir_world_grid.h"
namespace wt_sensor {
// Reusable scratch belongs to one observer query. Signature/pose objects and
// actual grid nodes belong to an immutable tick snapshot owned by the host.
struct IrSceneGridContext {
    IrWorldGridServices grid;
    IrWorldVector selected;
    IrSceneSource* optical;unsigned optical_capacity;
    void* storage_context;
    unsigned (*reserve_optical)(void*,IrSceneGridContext&,unsigned);
    IrSceneBindings environment;
    unsigned dependency;
};
inline unsigned ir_scene_grid_enumerate(void* pointer,const IrSceneQuery& q,IrSceneSpan& span){
    auto& c=*static_cast<IrSceneGridContext*>(pointer);c.dependency=0;c.selected.count=0;
    if(ir_world_enumerate(q,c.selected,c.grid)){c.dependency=2;return 2;}
    if(c.selected.count>c.optical_capacity){
        if(!c.reserve_optical || c.reserve_optical(c.storage_context,c,c.selected.count) || c.optical_capacity<c.selected.count){c.dependency=2;return 2;}
    }
    if(c.selected.count && !c.optical){c.dependency=2;return 2;}
    for(unsigned j=0;j<c.selected.count;++j){
        const auto* source=c.selected.data[j].optical;
        if(!source){c.dependency=2;return 2;}c.optical[j]=*source;
    }
    span={c.optical,c.selected.count,nullptr,false};return 0;
}
inline bool ir_scene_grid_ray(void* pointer,const IrSceneRay& q,float& distance,unsigned& identity){
    auto& c=*static_cast<IrSceneGridContext*>(pointer);
    if(!c.environment.ray){c.dependency=2;return false;}
    return c.environment.ray(c.environment.context,q,distance,identity);
}
inline bool ir_scene_grid_visibility(void* pointer,const float* origin,const float* direction,float distance,unsigned mask,bool a,bool b,bool d){
    auto& c=*static_cast<IrSceneGridContext*>(pointer);
    if(!c.environment.visibility){c.dependency=2;return false;}
    return c.environment.visibility(c.environment.context,origin,direction,distance,mask,a,b,d);
}
inline unsigned ir_scene_grid_status(void* pointer){
    auto& c=*static_cast<IrSceneGridContext*>(pointer);if(c.dependency)return 2;
    if(!c.environment.status || c.environment.status(c.environment.context)){c.dependency=2;return 2;}
    return 0;
}
inline IrSceneBindings ir_scene_grid_bindings(IrSceneGridContext& c){
    return {&c,ir_scene_grid_enumerate,nullptr,ir_scene_grid_ray,ir_scene_grid_visibility,ir_scene_grid_status};
}
}
