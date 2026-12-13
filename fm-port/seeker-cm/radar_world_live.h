#pragma once
#include "radar_manager_runtime.h"
#include "radar_observation_source.h"
#include "radar_observation_clutter.h"
#include "radar_world_visibility.h"
#include "aircraft_scene_source.h"
#include "cm_source.h"
#include "cm_source_maximum.h"
namespace wt_sensor {
enum class RadarLiveKind {aircraft,countermeasure};
enum class RadarLiveDependency {none,registry,storage,source,availability,surface,water,ray,veto,chaff,ground,additional,owner};
struct RadarLiveEntry {
    bool registered=false;RadarLiveKind kind=RadarLiveKind::aircraft;
    AircraftSceneSourceContext* aircraft=nullptr;CmSourceContext* cm=nullptr;CmMotionState* cm_motion=nullptr;
    IrWorldUnit unit{};IrWorldProjectile projectile{};IrSceneSource optical{};IrWorldSource source{};
    unsigned projectile_registry_mask=0;bool projectile_registry_bound=false;
};
// Bind only actual current source contexts; metadata must be the native unit
// snapshot, not a manufactured eligibility record. Rebind after moving entries.
inline bool radar_live_aircraft(RadarLiveEntry& entry,AircraftSceneSourceContext& source,const IrWorldUnit& metadata,bool registered){
    if(unsigned(source.entity_id)!=(0xffff0000u|(metadata.identity&0x7ffu)))return false;
    entry.kind=RadarLiveKind::aircraft;entry.aircraft=&source;entry.cm=nullptr;entry.cm_motion=nullptr;entry.unit=metadata;entry.optical=aircraft_scene_source_interface(source);entry.registered=registered;
    entry.source={metadata.source_key,&entry.unit,nullptr,&entry.optical};return true;
}
inline void radar_live_countermeasure(RadarLiveEntry& entry,CmSourceContext& source,CmMotionState& motion,
        unsigned long long actor_key,unsigned long long source_key,unsigned registry_mask,bool registered){
    entry.kind=RadarLiveKind::countermeasure;entry.aircraft=nullptr;entry.cm=&source;entry.cm_motion=&motion;entry.projectile=cm_source_projectile(source,actor_key,source_key);entry.optical=cm_source_interface(source);entry.registered=registered;entry.projectile_registry_mask=registry_mask;entry.projectile_registry_bound=true;
    entry.source={source_key,nullptr,&entry.projectile,&entry.optical};
}
struct RadarLiveArena {unsigned char* data=nullptr;unsigned capacity=0,used=0;
    void* take(unsigned count,unsigned stride,unsigned alignment){if(!data || !alignment || used>capacity)return nullptr;unsigned padding=(alignment-used%alignment)%alignment;
        if(padding>capacity-used || (count && stride>(capacity-used-padding)/count))return nullptr;void* out=data+used+padding;used+=padding+count*stride;return out;}
};
struct RadarLiveEnvironment {
    void* context=nullptr;
    bool (*water_height)(void*,const float*,bool&,float&)=nullptr; //14348cf60
    bool (*ray)(void*,const IrWorldSource&,unsigned,const float*,const float*,float,float,float,float&,float&,unsigned char&)=nullptr; //1413d97b0/14413ffb0
    bool (*visibility_veto)(void*,const float*,const float*,float,unsigned,bool&)=nullptr; //1405f4770
    bool (*chaff)(void*,const float*,const float*,float&)=nullptr; //1413d9ca0
    unsigned (*additional_sources)(void*,const IrSceneQuery&,unsigned,float,float,IrWorldVector&)=nullptr; //1405fa4f0
};
struct RadarLiveWorld {
    RadarLiveEntry* entries=nullptr;unsigned entry_count=0;bool registry_bound=false;
    const IrWorldUnit* const* unit_slots=nullptr;unsigned unit_slot_count=0;bool unit_slots_bound=false;
    const CmSpatialGrid *air=nullptr,*ground=nullptr,*projectiles=nullptr;
    RadarLiveArena* arena=nullptr;
    unsigned reference_epoch=0;bool reference_epoch_bound=false;
    IrWorldSourceServices conditional{}; //Actual conditional predicates/ECS refresh, if reached.
    RadarLiveEnvironment environment{};RadarSourceSettings source_settings{};RadarVisibilitySettings visibility_settings{};
    const radar_lift::Region* ground_globals=nullptr;unsigned ground_global_count=0;RadarGroundScratch* ground_scratch=nullptr;
    unsigned long long ground_instruction_limit=0,ground_instructions=0;
    bool mounted_absence_bound=false; //Current1430f7bf0 exact-key resource census, not absence of callbacks.
    RadarLiveDependency dependency=RadarLiveDependency::none;
    RadarLiveEntry* by_source(unsigned long long key){if(!registry_bound || (entry_count && !entries)){dependency=RadarLiveDependency::registry;return nullptr;}
        for(unsigned j=0;j<entry_count;++j)if(entries[j].registered && entries[j].source.source_key==key)return entries+j;return nullptr;}
    RadarLiveEntry* by_actor(unsigned long long key){if(!registry_bound || (entry_count && !entries)){dependency=RadarLiveDependency::registry;return nullptr;}
        for(unsigned j=0;j<entry_count;++j)if(entries[j].registered){auto& e=entries[j];if((e.source.unit && e.source.unit->key==key)||(e.source.projectile && e.source.projectile->key==key))return &e;}return nullptr;}
};
inline bool radar_live_source_ok(const RadarLiveEntry& entry){return entry.optical.status && !entry.optical.status(entry.optical.candidate.context);}
inline unsigned radar_live_unit(void* pointer,unsigned index,const IrWorldUnit*& output){auto& w=*static_cast<RadarLiveWorld*>(pointer);
    if(!w.unit_slots_bound || (w.unit_slot_count && !w.unit_slots)){w.dependency=RadarLiveDependency::registry;return 2;}output=index<w.unit_slot_count?w.unit_slots[index]:nullptr;return 0;}
inline unsigned radar_live_projectile(void* pointer,unsigned kind,unsigned identity,const IrWorldProjectile*& output){auto& w=*static_cast<RadarLiveWorld*>(pointer);output=nullptr;
    if(!w.registry_bound || (w.entry_count && !w.entries)){w.dependency=RadarLiveDependency::registry;return 2;}
    for(unsigned j=0;j<w.entry_count;++j){auto& e=w.entries[j];if(!e.registered || e.kind!=RadarLiveKind::countermeasure || e.projectile.identity!=identity)continue;
        if(!e.projectile_registry_bound || kind>=4){w.dependency=RadarLiveDependency::registry;return 2;}if(e.projectile_registry_mask&(1u<<kind)){output=&e.projectile;return 0;}}
    return 0;
}
inline unsigned radar_live_source(void* pointer,unsigned long long key,IrWorldSource& out){auto& w=*static_cast<RadarLiveWorld*>(pointer);auto* e=w.by_source(key);if(!e){w.dependency=RadarLiveDependency::source;return 2;}out=e->source;return 0;}
inline unsigned radar_live_actor(void* pointer,unsigned long long key,IrWorldSource& out){auto& w=*static_cast<RadarLiveWorld*>(pointer);auto* e=w.by_actor(key);if(!e){w.dependency=RadarLiveDependency::source;return 2;}out=e->source;return 0;}
inline unsigned radar_live_reserve(void* pointer,IrWorldVector& out,unsigned capacity){auto& w=*static_cast<RadarLiveWorld*>(pointer);
    if(!w.arena || out.count>capacity){w.dependency=RadarLiveDependency::storage;return 2;}auto* data=static_cast<IrWorldSource*>(w.arena->take(capacity,sizeof(IrWorldSource),alignof(IrWorldSource)));
    if(!data || (out.count && !out.data)){w.dependency=RadarLiveDependency::storage;return 2;}if(out.count)__builtin_memcpy(data,out.data,out.count*sizeof(IrWorldSource));out.data=data;out.capacity=capacity;return 0;
}
inline unsigned radar_live_owner(void* pointer,const IrWorldProjectile& projectile,const IrWorldUnit*& out){auto& w=*static_cast<RadarLiveWorld*>(pointer);
    if(w.conditional.owner)return w.conditional.owner(w.conditional.context,projectile,out);
    auto* e=w.by_source(projectile.source_key);if(!e || !e->cm_motion || !w.reference_epoch_bound){w.dependency=RadarLiveDependency::owner;return 2;}
    const auto& motion=*e->cm_motion;if(((unsigned(motion.owner58)&1u)|w.reference_epoch)!=motion.owner_epoch64){w.dependency=RadarLiveDependency::owner;return 2;}
    unsigned long long key=motion.owner58&~1ull;out=nullptr;if(!key)return 0;auto* owner=w.by_actor(key);if(!owner || !owner->source.unit){w.dependency=RadarLiveDependency::owner;return 2;}out=owner->source.unit;return 0;
}
inline unsigned radar_live_properties(void* pointer,const IrWorldProjectile& projectile,IrWorldProjectileProperties& out){auto& w=*static_cast<RadarLiveWorld*>(pointer);auto* e=w.by_source(projectile.source_key);return e&&e->cm?cm_source_properties(*e->cm,out):2;}
inline unsigned radar_live_special(void* pointer,const IrWorldProjectile& projectile,bool& out){auto& w=*static_cast<RadarLiveWorld*>(pointer);auto* e=w.by_source(projectile.source_key);return e&&e->cm?cm_source_special(*e->cm,out):2;}
inline unsigned radar_live_distance(void* pointer,const IrWorldProjectile& projectile,float& out){auto& w=*static_cast<RadarLiveWorld*>(pointer);auto* e=w.by_source(projectile.source_key);return e&&e->cm?cm_source_distance(*e->cm,out):2;}
inline unsigned radar_live_category(void* p,const IrWorldUnit& u,unsigned char& out){auto& w=*static_cast<RadarLiveWorld*>(p);return w.conditional.category?w.conditional.category(w.conditional.context,u,out):2;}
inline unsigned radar_live_predicate(void* p,const IrWorldUnit& a,const IrWorldUnit& b,bool& out){auto& w=*static_cast<RadarLiveWorld*>(p);return w.conditional.predicate?w.conditional.predicate(w.conditional.context,a,b,out):2;}
inline unsigned radar_live_related(void* p,const IrWorldUnit& a,const IrWorldUnit& b,bool& out){auto& w=*static_cast<RadarLiveWorld*>(p);return w.conditional.related?w.conditional.related(w.conditional.context,a,b,out):2;}
inline unsigned radar_live_visible(void* p,const IrWorldUnit& a,const IrWorldUnit& b,bool paired,bool& out){auto& w=*static_cast<RadarLiveWorld*>(p);return w.conditional.visible?w.conditional.visible(w.conditional.context,a,b,paired,out):2;}
inline unsigned radar_live_extent(void* pointer,const IrWorldSource& source,float* out){auto& w=*static_cast<RadarLiveWorld*>(pointer);auto* e=w.by_source(source.source_key);
    if(!e || !radar_live_source_ok(*e) || !e->optical.candidate.extent_bounds)return 2;e->optical.candidate.extent_bounds(e->optical.candidate.context,out);return radar_live_source_ok(*e)?0:2;}
inline unsigned radar_live_position(void* pointer,const IrWorldSource& source,float time,float* out){auto& w=*static_cast<RadarLiveWorld*>(pointer);auto* e=w.by_source(source.source_key);
    if(!e || !radar_live_source_ok(*e) || !e->optical.candidate.pose)return 2;auto p=e->optical.candidate.pose(e->optical.candidate.context,time);if(!radar_live_source_ok(*e))return 2;__builtin_memcpy(out,p.position,12);return 0;}
inline IrWorldGridServices radar_live_grid_services(RadarLiveWorld& w){
    IrWorldSourceServices sources{&w,w.conditional.global_flags,w.conditional.visibility_setting,radar_live_unit,radar_live_projectile,radar_live_source,radar_live_category,radar_live_predicate,radar_live_related,radar_live_visible,radar_live_owner,radar_live_properties,radar_live_special,radar_live_distance};
    return {sources,w.air,w.ground,w.projectiles,radar_live_actor,radar_live_reserve,nullptr,radar_live_extent,radar_live_position};
}
struct RadarLiveVisibility {
    RadarLiveWorld& world;RadarLiveEntry& entry;
    bool ray(unsigned index,const float* origin,const float* direction,float length,float tree,float now,float& first,float& second,unsigned char& clear){
        if(!world.environment.ray){world.dependency=RadarLiveDependency::ray;return false;}return world.environment.ray(world.environment.context,entry.source,index,origin,direction,length,tree,now,first,second,clear);
    }
    bool visibility_veto(const float* origin,const float* direction,float distance,unsigned mask,bool& out){if(!world.environment.visibility_veto){world.dependency=RadarLiveDependency::veto;return false;}return world.environment.visibility_veto(world.environment.context,origin,direction,distance,mask,out);}
    bool chaff(const float* origin,const float* end,float& out){if(!world.environment.chaff){world.dependency=RadarLiveDependency::chaff;return false;}return world.environment.chaff(world.environment.context,origin,end,out);}
};
struct RadarLiveReturnSource {
    RadarLiveWorld& world;RadarLiveEntry& entry;const unsigned char* mode;unsigned observer_index;bool observer_index_present;
    bool availability(unsigned family,unsigned mask,float scale,float& out){
        if(!radar_live_source_ok(entry))return false;
        if(entry.kind==RadarLiveKind::aircraft)return entry.aircraft && aircraft_scene_maximum(*entry.aircraft,family,mask,scale,out);
        if(!entry.cm){world.dependency=RadarLiveDependency::availability;return false;}return cm_source_maximum(*entry.cm,family,mask,scale,out);
    }
    bool part_bounds(int part,RadarSourceBounds& out){if(!radar_live_source_ok(entry) || !entry.optical.candidate.bounds)return false;float bounds[6];entry.optical.candidate.bounds(entry.optical.candidate.context,part,bounds);if(!radar_live_source_ok(entry))return false;__builtin_memcpy(&out,bounds,24);return true;}
    bool pose(float time,RadarSourcePose& out){if(!radar_live_source_ok(entry) || !entry.optical.candidate.pose)return false;auto p=entry.optical.candidate.pose(entry.optical.candidate.context,time);if(!radar_live_source_ok(entry))return false;__builtin_memcpy(out.position,p.position,12);__builtin_memcpy(out.quaternion,p.quaternion,16);__builtin_memcpy(out.velocity,p.velocity,12);return true;}
    bool water_height(const float* point,bool& present,float& out){if(!world.environment.water_height){world.dependency=RadarLiveDependency::water;return false;}return world.environment.water_height(world.environment.context,point,present,out);}
    bool surface_height(float& out){if(entry.kind==RadarLiveKind::aircraft)return entry.aircraft && aircraft_scene_surface_height(*entry.aircraft,out);return entry.cm && cm_source_surface_height(*entry.cm,out)==0;}
    bool extent_bounds(RadarSourceBounds& out){float bounds[6];if(radar_live_extent(&world,entry.source,bounds))return false;__builtin_memcpy(&out,bounds,24);return true;}
    bool signature(RadarSourceSignatureRequest& request,Record& out){
        if(!radar_live_source_ok(entry) || !entry.optical.candidate.signature)return false;
        if(entry.kind==RadarLiveKind::aircraft){
            if(!entry.aircraft || !observer_index_present){world.dependency=RadarLiveDependency::source;return false;}
            unsigned saved=entry.aircraft->observer_index;entry.aircraft->observer_index=observer_index;
            entry.optical.candidate.signature(entry.optical.candidate.context,request,out);entry.aircraft->observer_index=saved;
        }else entry.optical.candidate.signature(entry.optical.candidate.context,request,out);
        return radar_live_source_ok(entry);
    }
    bool visibility(const unsigned char*,const unsigned char* query,const float* frame,float tree,float time,RadarReturnVisibility& out){RadarLiveVisibility scene{world,entry};RadarTrackingMath math;math.fused=world.source_settings.numerical.fused;return radar_return_visibility(mode,query,frame,tree,time,world.visibility_settings,out,scene,math);}
};
inline unsigned radar_live_return(void* pointer,const IrWorldSource& source,const RadarObservationPacket& packet,RadarReturnVisibility& seen,RadarReturn& out,RadarAggregateTarget& target,RadarReturnStatus& status){
    auto& w=*static_cast<RadarLiveWorld*>(pointer);auto* entry=w.by_source(source.source_key);if(!entry){w.dependency=RadarLiveDependency::source;return 2;}
    RadarLiveReturnSource adapter{w,*entry,packet.mode,packet.observer_index,packet.observer_index_present};status=radar_source_return(packet,w.source_settings,seen,out,adapter);if(status==RadarReturnStatus::dependency)return 2;
    target.source=entry->source.source_key;target.side=entry->kind==RadarLiveKind::aircraft?entry->unit.side1010:unsigned(cm_source_side68(*entry->cm));return 0;
}
inline unsigned radar_live_clutter(void* pointer,const RadarObservationPacket& packet,float threshold,float range,float closure,RadarAggregateClutter& out){
    auto& w=*static_cast<RadarLiveWorld*>(pointer);if(!w.ground_globals || !w.ground_scratch){w.dependency=RadarLiveDependency::ground;return 2;}unsigned long long instructions=0;
    bool ok=radar_missile_clutter(packet,threshold,range,closure,w.ground_globals,w.ground_global_count,w.source_settings.numerical.fused,*w.ground_scratch,w.ground_instruction_limit,instructions,out);w.ground_instructions+=instructions;
    if(!ok){w.dependency=RadarLiveDependency::ground;return 2;}return 0;
}
inline unsigned radar_live_id(void* pointer,unsigned long long key,int& out){auto& w=*static_cast<RadarLiveWorld*>(pointer);auto* entry=w.by_source(key);if(!entry || !entry->optical.identity)return 2;out=entry->optical.identity(entry->optical.candidate.context);return 0;}
inline unsigned radar_live_source_position(void* pointer,unsigned long long key,float time,float* out){auto& w=*static_cast<RadarLiveWorld*>(pointer);auto* entry=w.by_source(key);return entry?radar_live_position(pointer,entry->source,time,out):2;}
inline unsigned radar_live_search_pose(void* pointer,const IrWorldSource& source,float time,RadarSearchTarget& out){auto& w=*static_cast<RadarLiveWorld*>(pointer);auto* entry=w.by_source(source.source_key);if(!entry || !radar_live_source_ok(*entry))return 2;
    if(!entry->optical.candidate.pose)return 2;auto pose=entry->optical.candidate.pose(entry->optical.candidate.context,time);if(!radar_live_source_ok(*entry))return 2;__builtin_memcpy(out.position,pose.position,12);__builtin_memcpy(out.velocity,pose.velocity,12);return 0;}
inline unsigned radar_live_additional(void* pointer,const IrSceneQuery& query,unsigned mask,float strength,float threshold,IrWorldVector& out){auto& w=*static_cast<RadarLiveWorld*>(pointer);
    if(w.environment.additional_sources)return w.environment.additional_sources(w.environment.context,query,mask,strength,threshold,out);
    if(w.mounted_absence_bound && w.registry_bound && (!w.entry_count || w.entries)){
        for(unsigned j=0;j<w.entry_count;++j){const auto& e=w.entries[j];if(!e.registered)continue;
            if(e.kind==RadarLiveKind::aircraft){if(!e.aircraft || !e.aircraft->auxiliary[1].bound || e.aircraft->auxiliary[1].count){w.dependency=RadarLiveDependency::additional;return 2;}}
            else if(!e.cm || e.cm->runtime.attachment_present){w.dependency=RadarLiveDependency::additional;return 2;}
        }
        return 0; //No mounted producer exists to insert into1405f8000's registry.
    }
    w.dependency=RadarLiveDependency::additional;return 2;
}
inline void radar_live_bind_runtime(RadarLiveWorld& world,RadarSeekerRuntime& runtime){
    auto grid=radar_live_grid_services(world);runtime.observation_bindings.world=grid;runtime.observation_bindings.context=&world;runtime.observation_bindings.target_return=radar_live_return;runtime.observation_bindings.clutter=radar_live_clutter;runtime.observation_bindings.source_id=radar_live_id;runtime.observation_bindings.source_position=radar_live_source_position;runtime.observation_bindings.additional_sources=radar_live_additional;
    runtime.search_bindings.world=grid;runtime.search_bindings.context=&world;runtime.search_bindings.pose=radar_live_search_pose;
}
inline unsigned radar_live_status(void* pointer){auto& w=*static_cast<RadarLiveWorld*>(pointer);return w.dependency==RadarLiveDependency::none?0:2;}
}
