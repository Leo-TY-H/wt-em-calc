#pragma once
#include "aircraft_signature.h"
namespace wt_sensor {
// Adapter for the supplied frozen FM source, NOT current aces.exe unit offsets.
// Roots: fm_sensor_export.h / page fm_target. Per-field mapping is recorded in
// specs/current-aircraft-signatures.md and tools/fm_inputs.py. Guest is required
// to implement bool read(unsigned long long,void*,unsigned). It must propagate
// missing regions, never fill them with inferred values. Arena is caller-owned,
// reset before sampling, and outlives every source query using the result.
struct FmSignatureArena {
    unsigned char* data;unsigned size,used;
    void* take(unsigned count,unsigned stride,unsigned alignment){
        if(!alignment || (alignment&(alignment-1)) || used>size)return nullptr;
        unsigned padding=(alignment-(used&(alignment-1)))&(alignment-1);
        if(padding>size-used || (count && stride>(size-used-padding)/count))return nullptr;
        void* result=data+used+padding;used+=padding+count*stride;return result;
    }
};
enum class FmSignatureReadStatus {ok,guest_memory,storage,engine_capacity};
struct FmSignatureReadError {FmSignatureReadStatus status;unsigned long long address;unsigned bytes;};
template<class Guest> struct FmSignatureReader {
    Guest& guest;FmSignatureArena& arena;FmSignatureReadError error{FmSignatureReadStatus::ok,0,0};
    template<class T> bool field(unsigned long long address,T& value){
        if(guest.read(address,&value,sizeof(value)))return true;
        error={FmSignatureReadStatus::guest_memory,address,sizeof(value)};return false;
    }
    template<class T> bool array(unsigned long long address,unsigned count,const T*& value){
        if(!count){value=nullptr;return true;}
        auto* p=static_cast<T*>(arena.take(count,sizeof(T),alignof(T)));
        if(!p){error={FmSignatureReadStatus::storage,address,0};return false;}
        if(!guest.read(address,p,count*sizeof(T))){error={FmSignatureReadStatus::guest_memory,address,count*unsigned(sizeof(T))};return false;}
        value=p;return true;
    }
};
// Read actual source values every sample, including turbine tables. This makes
// no assumption that an authored table remains immutable during flight. A later
// cache may be introduced only with proven producer/invalidation semantics.
template<class Guest> inline FmSignatureReadError fm_signature_sample(Guest& guest,
        unsigned long long fm,unsigned char precise,float altitude_limit,float density_scale,
        FmSignatureArena& arena,AircraftSignatureState& output){
    FmSignatureReader<Guest> r{guest,arena};AircraftSignatureState state{};
    auto& env=state.environment;env.precise=precise;env.altitude_limit=altitude_limit;env.density_scale=density_scale;
    unsigned long long owner=0;
    if(!r.field(fm+0x55a0,owner) || !r.field(owner+0x25f78,state.engine_count) || !r.field(owner+0x26000,state.propeller_count)
        || !r.field(fm+0x1560,env.altitude) || !r.field(fm+0x1618,env.longitudinal_speed)
        || !r.field(fm+0x8464,env.mach) || !r.field(fm+0x7530,state.dimension_7330) || !r.field(fm+0x7558,state.dimension_7358))return r.error;
    // The original observation record has sixteen omega/afterburner slots.
    if(state.engine_count>16)return {FmSignatureReadStatus::engine_capacity,owner+0x25f78,4};
    auto* engines=static_cast<AircraftEngine*>(arena.take(state.engine_count,sizeof(AircraftEngine),alignof(AircraftEngine)));
    if(state.engine_count && !engines)return {FmSignatureReadStatus::storage,owner+0x25f80,0};
    for(unsigned i=0;i<state.engine_count;++i){
        auto& e=engines[i];e=AircraftEngine{};unsigned long long engine=0,p=0,pose=0;unsigned char kind=0,afterburner=0;
        if(!r.field(owner+0x25f80+8ull*i,engine) || !r.field(engine,p) || !r.field(engine+8,pose)
            || !r.field(p,kind) || !r.field(engine+0x28,e.omega) || !r.field(engine+0xbc,afterburner)
            || !r.field(engine+0x12,e.nozzle_flag) || !r.field(pose+4,e.position) || !r.field(pose+0x10,e.axis))return r.error;
        e.afterburner=afterburner!=0;e.properties.kind=kind;auto& props=e.properties;
        if(!r.field(p+0xc,props.power) || !r.field(p+0x10,props.thrust) || !r.field(p+0x144,props.nominal_omega)
            || !r.field(p+0x15c,props.inverse_omega) || !r.field(p+0x1ec,props.boost)
            || !r.field(p+0x1e4,props.afterburner_mode) || !r.field(p+0x24a,props.afterburner_enabled))return r.error;
        if(kind>=2 && e.nozzle_flag==1){unsigned long long source=0;
            if(!r.field(engine+0x328,source) || !r.field(source,e.nozzle_count))return r.error;
            auto* nozzles=static_cast<float(*)[3]>(arena.take(e.nozzle_count,12,alignof(float)));
            if(e.nozzle_count && !nozzles)return {FmSignatureReadStatus::storage,source,0};
            for(unsigned j=0;j<e.nozzle_count;++j)if(!r.field(source+0x2c+0x198ull*j,nozzles[j]))return r.error;
            e.nozzles=nozzles;
        }
        if(kind==2 || kind==5 || kind==6){
            unsigned long long turbine=0,ptr=0;unsigned enabled=0;auto& t=e.turbine;
            if(!r.field(engine+0x320,turbine) || !r.field(turbine+0x10,t.density_count) || !r.field(turbine+0x30,t.speed_count)
                || !r.field(turbine+0x60,t.cell_count) || !r.field(turbine+0xa8,t.mode_count) || !r.field(turbine+0xb0,enabled)
                || !r.field(turbine+0x38,t.bases) || !r.field(turbine+0x48,t.maximum_afterburner) || !r.field(turbine+0x70,t.maximum_omega))return r.error;
            t.modes_enabled=enabled!=0;
            if(!r.field(turbine,ptr) || !r.array(ptr,t.density_count,t.density)
                || !r.field(turbine+0x20,ptr) || !r.array(ptr,t.speed_count,t.speed)
                || !r.field(turbine+0x50,ptr) || !r.array(ptr,t.cell_count,t.cells)
                || !r.field(turbine+0x98,ptr) || !r.array(ptr,t.mode_count,t.modes))return r.error;
            if(t.mode_count){unsigned last=0;
                for(unsigned j=0;j<t.mode_count;++j)if(t.modes[j].index>last)last=t.modes[j].index;
                if(last==0xffffffffu)return {FmSignatureReadStatus::storage,turbine+0xb4,0};
                if(!r.array(turbine+0xb4,last+1,t.mode_values))return r.error;
            }
        }
    }
    state.engines=engines;output=state;return r.error;
}
}
