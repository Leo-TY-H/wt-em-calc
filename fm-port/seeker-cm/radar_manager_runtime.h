#pragma once
#include "radar_manager_flight.h"
#include "radar_observation_world.h"
#include "radar_world_search_loop.h"
namespace wt_sensor {
struct RadarProviderBindings {
    void* context;
    bool (*view)(void*,IrInertialView&,bool&);
    bool (*illumination)(void*,const RadarParentProperties&,const RadarSeekerProperties&,const IrInertialProperties&,
                        const IrInertialState&,const IrInertialView&,float,RadarIllumination&);
};
// Reusable binding between the engine's missile state and the current radar
// modules. All fields are explicit caller-owned state/configuration. Source
// vector storage for observation and search must be independently owned when a
// reserve callback can invalidate its old buffer. No allocation or ideal-world
// producer is hidden in this adapter.
struct RadarSeekerRuntime {
    RadarProviderBindings providers{};
    RadarObservationWorldSettings observation_settings{};
    RadarObservationWorldBindings observation_bindings{};
    RadarSearchBindings search_bindings{};
    RadarModeSettings mode_settings{};
    const RadarSeekerProperties* properties=nullptr;
    RadarIllumination source{};int part=0;bool part_present=false,source_bound=false,fused=false;float scan_epoch=0.f;
    bool provider(IrInertialView& view,bool& present){return providers.view && providers.view(providers.context,view,present);}
    bool illumination(const RadarParentProperties& parent,const RadarSeekerProperties& seeker,const IrInertialProperties& navigation,
            const IrInertialState& state,const IrInertialView& view,float time,RadarIllumination& out){
        return providers.illumination && providers.illumination(providers.context,parent,seeker,navigation,state,view,time,out);
    }
    bool observe(unsigned channel,bool collect,RadarTrackingState& state,const RadarBodyFrame& previous,const RadarBodyFrame& current,
            RadarObservationResult& out,RadarReportBuffer& report){
        return properties && part_present && source_bound && radar_observation_current(*properties,channel,state,previous,current,source,part,collect,observation_settings,observation_bindings,out,report);
    }
    bool search(const RadarSeekerProperties& p,RadarTrackingState& state,const RadarBodyFrame& previous,const RadarBodyFrame& current,
            RadarObservationResult& out,RadarReportBuffer& report){
        return radar_search_current(p,state,previous,current,source,search_bindings,out,report,*this);
    }
    bool mode(const RadarSeekerProperties& p,RadarTrackingState& state,const RadarBodyFrame& previous,const RadarBodyFrame& current,
            unsigned mode,const RadarDesignation& designation,const RadarIllumination& illumination,bool suppress,float age,float epoch,RadarModeOutput& out){
        const auto* saved=properties;properties=&p;source=illumination;source_bound=true;scan_epoch=epoch;RadarTrackingMath math;math.fused=fused;
        bool ok=radar_mode_update(p,state,previous,current,mode,designation,suppress,age,mode_settings,out,*this,math)==RadarModeStatus::ok;properties=saved;return ok;
    }
};
inline unsigned radar_parent_runtime_seeker(RadarSeekerRuntime& runtime,const unsigned char* image,RadarTrackingState& state,
        const RadarBodyFrame& previous,const RadarBodyFrame& body,unsigned mode,const RadarDesignation& designation,
        const RadarIllumination& source,int part,float age,bool suppress,float epoch,RadarModeOutput& output){
    RadarSeekerProperties p;if(!radar_properties_view(image,0x408,p))return 2;runtime.part=part;runtime.part_present=true;
    return runtime.mode(p,state,previous,body,mode,designation,source,suppress,age,epoch,output)?0:2;
}
}
