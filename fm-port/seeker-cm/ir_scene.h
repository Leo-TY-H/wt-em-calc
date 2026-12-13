#pragma once
#include "optical_candidate.h"
#include "optical_sun.h"
namespace wt_sensor {
// Logical fields written at 14414c999..14414ca95. Padding is not model data.
struct IrSceneQuery {
    float origin[3],axis[3],cosine,minimum,maximum,time;
    unsigned family,context_identity,selection_flags;
    unsigned char option4,option5,option6,option12,option13;
    float target_radius_min;
};
struct IrSceneSource {
    CandidateServices candidate;
    int (*part_count)(void*);
    PartDirection (*part_direction)(void*,const float*,int,float);
    int (*identity)(void*);
    // Zero means all required data for the just-completed call was supplied.
    // A source must never encode an unimplemented producer as zero signal.
    unsigned (*status)(void*);
};
struct IrSceneSpan {const IrSceneSource* sources;unsigned count;void* token;bool release_required;};
struct IrSceneRay {
    const IrSceneSource* source; // Native target pointer; null for the Sun.
    const float* origin;float* direction;float maximum,minimum,scale;
};
struct IrSceneBindings {
    void* context;
    unsigned (*enumerate)(void*,const IrSceneQuery&,IrSceneSpan&);
    void (*release)(void*,IrSceneSpan&);
    bool (*ray)(void*,const IrSceneRay&,float&,unsigned&);
    bool (*visibility)(void*,const float*,const float*,float,unsigned,bool,bool,bool);
    unsigned (*status)(void*);
};
struct IrSceneSettings {
    // Current observer global 147b2466e selects this collector path when ==1.
    unsigned char collector,query_option4,query_option6;
    bool finite_sides,fused;
    unsigned aim_sources_mask,context_identity;
    float candidate_threshold,direction_threshold,ray_scale;
    SunEnvironment sun;
};
struct IrSceneWork {
    const unsigned char* properties;
    const IrSceneSettings* settings;
    const IrSceneBindings* world;
    IrSceneSpan span{};unsigned status=0;
    const IrSceneSource* current=nullptr;
    const float* frame=nullptr;
    SunSignal solar{};
    unsigned check(){
        if(status)return status;
        if(current && current->status){unsigned r=current->status(current->candidate.context);if(r)status=2;}
        if(!status && world->status){unsigned r=world->status(world->context);if(r)status=2;}
        return status;
    }
    static bool candidate(void* pointer,unsigned mask,float gain,float threshold,float start,float end,BandCandidate& out){
        auto& w=*static_cast<IrSceneWork*>(pointer);if(w.check())return false;
        bool result=optical_candidate(image_word(w.properties,0),image_float(w.properties,0x30),w.frame,start,end,
            mask,gain,threshold,w.settings->finite_sides,w.settings->fused,out,w.current->candidate);
        return !w.check() && result;
    }
    static int part_count(void* pointer){auto& w=*static_cast<IrSceneWork*>(pointer);if(w.check())return 0;int n=w.current->part_count(w.current->candidate.context);w.check();return n;}
    static PartDirection part_direction(void* pointer,int part,float time){
        auto& w=*static_cast<IrSceneWork*>(pointer);if(w.check())return {};
        auto value=w.current->part_direction(w.current->candidate.context,w.frame+9,part,time);w.check();return value;
    }
    static bool ray(void* pointer,const float* origin,const float* direction,float maximum,float& distance){
        auto& w=*static_cast<IrSceneWork*>(pointer);if(w.check())return false;
        if(!w.world->ray){w.status=2;return false;}
        float local[3];copy3(local,direction);unsigned identity=0;
        IrSceneRay request{w.current,origin,local,maximum,0.f,w.settings->ray_scale};
        bool result=w.world->ray(w.world->context,request,distance,identity);return !w.check() && result;
    }
    static bool visibility(void* pointer,const float* origin,const float* direction,float distance,unsigned mask){
        auto& w=*static_cast<IrSceneWork*>(pointer);if(w.check())return true;
        if(!w.world->visibility){w.status=2;return true;}
        bool result=w.world->visibility(w.world->context,origin,direction,distance,mask,false,true,false);
        w.check();return result;
    }
    static bool sample(void* pointer,unsigned index,const float* frame,float start,float end,signed char hint,
                       signed char& part,BandCache& cache,BandOutput& out){
        auto& w=*static_cast<IrSceneWork*>(pointer);if(w.status)return false;
        w.current=w.span.sources+index;w.frame=frame;const auto& s=*w.current;
        if(!s.candidate.pose || !s.candidate.bounds || !s.candidate.extent_bounds || !s.candidate.signature ||
           !s.part_count || !s.part_direction || !s.identity || !s.status){w.status=2;return false;}
        if(w.check())return false;
        BandProperties p{};for(unsigned j=0;j<10;++j)p.gains[j]=image_float(w.properties,4+j*4);
        p.background_factor=image_float(w.properties,0x48);p.cosine=image_float(w.properties,0x30);
        p.signature_type=image_word(w.properties,0);p.offset_mask=w.settings->aim_sources_mask;p.allow_offset=w.properties[0x4c]!=0;
        BandServices services{&w,candidate,part_count,part_direction,ray,visibility};
        bool accepted=optical_band(p,frame,start,end,hint,part,cache,out,services,w.settings->candidate_threshold);
        return !w.check() && accepted;
    }
    static int identity(void* pointer,unsigned index){
        auto& w=*static_cast<IrSceneWork*>(pointer);if(w.status)return -1;w.current=w.span.sources+index;
        int id=w.current->identity(w.current->candidate.context);w.check();return id;
    }
    static bool sun_ray(void* pointer,const float* origin,float* direction,float maximum,float scale,float& distance,unsigned& identity){
        auto& w=*static_cast<IrSceneWork*>(pointer);if(w.check())return false;
        if(!w.world->ray){w.status=2;return false;}
        IrSceneRay request{nullptr,origin,direction,maximum,0.f,scale};bool result=w.world->ray(w.world->context,request,distance,identity);
        return !w.check() && result;
    }
    static const SunSignal* deferred_sun(void* pointer,const float* frame){
        auto& w=*static_cast<IrSceneWork*>(pointer);w.current=nullptr;if(w.check())return nullptr;
        SunRayService service{&w,sun_ray};unsigned result=infrared_sun(w.properties,frame,frame+9,w.settings->sun,service,w.solar);
        if(result){w.status=2;return nullptr;}return w.check()?nullptr:&w.solar;
    }
};
// Connects current 14414c470 -> 144150e80 -> 14414ba40 -> signature and the
// deferred Sun ray. Native enumeration is an explicit world binding: its
// order is used verbatim, with no distance/brightness sort or deduplication.
// Result: 0=no observation, 1=observation, 2=unimplemented world/branch.
// Dependencies leave parent state/output/part unchanged. Callbacks read an
// immutable world snapshot; an enclosing transaction owns any external state.
inline unsigned ir_scene_observe(const unsigned char* properties,unsigned char* state,const float* body,
        float dt,bool collect,bool query,bool surface_option,signed char& part,ObservationOutput& output,
        const IrSceneSettings& settings,const IrSceneBindings& world){
    (void)surface_option; // Current supported domain has no cached/surface target.
    if(!properties || !state || !body || image_word(properties,0)!=4 || properties[0x70] || state[0x3c] ||
       settings.collector!=1 || !world.enumerate || !world.status)return 2;
    unsigned char local[104];__builtin_memcpy(local,state,104);ObservationOutput out=output;signed char selected=part;
    float angles[2]={image_float(local,12),image_float(local,16)},frame[12];optical_frame(body+3,angles,body,frame);
    IrSceneQuery request{};copy3(request.origin,body);copy3(request.axis,frame);
    request.cosine=smin(image_float(properties,0x30)*.9900000095367432f,.9998477101325989f);
    request.minimum=0.f;request.maximum=image_float(properties,0x3c);request.time=body[10];request.family=4;
    request.context_identity=settings.context_identity;request.selection_flags=(properties[0x4e]?0x7cu:0x60u)+unsigned(properties[0x4d])*2u;
    request.option4=settings.query_option4;request.option5=1;request.option6=settings.query_option6;request.option12=query;request.option13=0;
    request.target_radius_min=image_float(properties,0x50);
    IrSceneWork work{};work.properties=properties;work.settings=&settings;work.world=&world;
    unsigned status=world.enumerate(world.context,request,work.span);
    if(status || (work.span.count && !work.span.sources) || (work.span.release_required && !world.release)){
        if(work.span.release_required && world.release)world.release(world.context,work.span);return 2;
    }
    if(work.check()){if(work.span.release_required)world.release(world.context,work.span);return work.status;}
    ObservationServices services{&work,work.span.count,IrSceneWork::sample,IrSceneWork::identity};
    // The ordinary IR attenuation is the native 1.0 branch at 14414c67f.
    status=observe_unclustered(properties,local,body,dt,collect,selected,1.f,settings.direction_threshold,out,
        services,nullptr,IrSceneWork::deferred_sun,&work);
    unsigned dependency=work.check();work.current=nullptr;
    if(work.span.release_required)world.release(world.context,work.span);
    if(dependency)return dependency;
    if(work.check())return work.status;
    if(status==2)return 2;
    __builtin_memcpy(state,local,104);part=selected;output=out;return status;
}
}
