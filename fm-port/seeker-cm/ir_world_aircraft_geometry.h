#pragma once
#include "optical_candidate.h"
namespace wt_sensor {
struct IrAircraftGeometry {
    float cached_bounds228[6];unsigned short kind8c;
    // Needed only for native unit kinds3/5. Aircraft constructor supplies0.
    const float* kind3_offset;const float* kind5_offset;
    bool visual1098_present,dynamic60_present,node_resource78_present;
    const unsigned* aim_indices260;unsigned aim_count268;
    const unsigned short* geometry_node_ids24;unsigned resource_node_count8;
    void* context;unsigned (*node_bounds)(void*,unsigned short,float*); //143634dc0
};
//140fce250..140fce3dd. Native part indices wrap, while missing/invalid native
//geometry falls back to the actual cached unit box. An unavailable producer
//is distinct from a present resource's intentionally invalid bounds.
inline unsigned ir_aircraft_bounds(const IrAircraftGeometry& g,int part,float* out){
    bool selected=g.visual1098_present && g.dynamic60_present && g.aim_count268 && part>=0;
    if(selected && g.node_resource78_present){
        if(!g.aim_indices260)return 2;
        unsigned node=g.aim_indices260[unsigned(part)%g.aim_count268];
        if(node<g.resource_node_count8){
            if(!g.geometry_node_ids24 || !g.node_bounds)return 2;float bounds[6];
            if(g.node_bounds(g.context,g.geometry_node_ids24[node],bounds))return 2;
            // Original JA only rejects ordered inverted bounds.
            if(!(bounds[0]>bounds[3] || bounds[1]>bounds[4] || bounds[2]>bounds[5])){__builtin_memcpy(out,bounds,24);return 0;}
        }
    }
    float bounds[6];__builtin_memcpy(bounds,g.cached_bounds228,24);
    const float* offset=g.kind8c==3?g.kind3_offset:g.kind8c==5?g.kind5_offset:nullptr;
    if((g.kind8c==3 || g.kind8c==5) && !offset)return 2;
    if(offset)for(unsigned j=0;j<6;++j)bounds[j]=bounds[j]+offset[j%3];
    __builtin_memcpy(out,bounds,24);return 0;
}
inline unsigned ir_aircraft_part_count(const IrAircraftGeometry& g){return g.visual1098_present && g.dynamic60_present?g.aim_count268:0;}
//140fce400..140fce41d: extent always uses unmodified cached bounds.
inline void ir_aircraft_extent(const IrAircraftGeometry& g,float* out){__builtin_memcpy(out,g.cached_bounds228,24);}
//140fce420..140fce465, source virtual+68. The aircraft scalar is read from
//the native physics state; it is not replaced by origin.y or a flat-ground guess.
inline unsigned ir_aircraft_surface_height(unsigned flags94,const float* physics6afc,
        const float* cached_bounds,float position_y,float& out){
    if((~flags94&0x8001u)==0){if(!physics6afc)return 2;out=*physics6afc;}
    else out=(cached_bounds[1]-cached_bounds[4])*.5f+position_y;
    return 0;
}
struct IrAircraftMeshNode {
    float local_bounds[6],radius;unsigned index_count;unsigned char shape,state_flags;
    //Current collision-instance matrix, not an arbitrary model/skeleton pose.
    const float* current_matrix;bool resource_present,index_in_resource,index_in_state;
};
inline void ir_aircraft_empty_bounds(float* out){
    unsigned bits[6]={0x7e7fffffu,0x7e7fffffu,0x7e7fffffu,0xfe7fffffu,0xfe7fffffu,0xfe7fffffu};__builtin_memcpy(out,bits,24);
}
//143634dc0/1432f4270/1432f4650, current-fleet mesh-node path. All141 selected
//current aim entries have shape0 and authored state_flags17. Changes to state
//flags are explicit inputs. A required relative-transform branch is a
//dependency, never silently replaced by a rest matrix.
inline unsigned ir_aircraft_mesh_bounds(const IrAircraftMeshNode& n,float* out){
    if(!n.resource_present || !n.index_in_resource || !n.index_in_state || !(n.state_flags&1) || n.radius<0.f){ir_aircraft_empty_bounds(out);return 0;}
    if(n.shape!=0 && n.shape!=5)return 2;
    if(!n.index_count){ir_aircraft_empty_bounds(out);return 0;}
    float identity[12]={1.f,0.f,0.f,0.f,1.f,0.f,0.f,0.f,1.f,0.f,0.f,0.f};const float* matrix=n.current_matrix;
    if((n.state_flags&0xa)==2)matrix=identity;
    else if(n.state_flags&8)return 2;
    if(!matrix)return 2;
    float center[3],half[3];
    for(unsigned j=0;j<3;++j){
        float low=n.local_bounds[j],high=n.local_bounds[j+3],extent=high-low;
        float needed=(smax(.00009999999747378752f,extent)-extent)*.5f;
        float epsilon=smax(smax(-low,low),smax(-high,high))*.0000002399999914359796f;
        float padding=needed>0.f?smax(epsilon,needed):0.f;
        low=low-padding;high=padding+high;center[j]=(high+low)*.5f;half[j]=(high-low)*.5f;
    }
    for(unsigned j=0;j<3;++j){
        float point=(matrix[6+j]*center[2]+(matrix[3+j]*center[1]+matrix[j]*center[0]))+matrix[9+j];
        float extent=smax(-matrix[6+j],matrix[6+j])*half[2]+(smax(-matrix[3+j],matrix[3+j])*half[1]+smax(-matrix[j],matrix[j])*half[0]);
        out[j]=point-extent;out[j+3]=point+extent;
    }
    return 0;
}
//144153f10..1441541df. Caller performs pose then bounds(part), in that order.
inline PartDirection ir_aircraft_part_direction(const float* origin,const CandidatePose& pose,const float* bounds){
    const float* q=pose.quaternion;float x=q[0],y=q[1],z=q[2],w=q[3];
    float cz=(bounds[5]+bounds[2])*.5f,cy=(bounds[4]+bounds[1])*.5f,cx=(bounds[3]+bounds[0])*.5f;
    float z2=z+z,wy=(w+w)*y,wx=w*(x+x),ww=(w*w+w*w)+(-1.f),xy=(x+x)*y;
    float dz=((((wx+y*z2)*cy+pose.position[2])+(z2*x-wy)*cx)-origin[2])+(z*z+z*z+ww)*cz;
    float dy=((((z2*w+xy)*cx+pose.position[1])+(y*z2-wx)*cz)+(y*y+y*y+ww)*cy)-origin[1];
    float dx=((((wy+z2*x)*cz+(xy-z2*w)*cy)+pose.position[0])+(x*x+x*x+ww)*cx)-origin[0];
    float distance=__builtin_sqrtf((dz*dz+dy*dy)+dx*dx),inverse=distance>4.e-19f?1.f/distance:0.f;
    return {{dx*inverse,dy*inverse,dz*inverse},distance};
}
//140474c68..140475199. Exact configured names are matched case-sensitively;
//when the block is absent, defaults are case-sensitive prefixes. The outer
//name loop and inner model-node loop both retain their source order. Repeated
//matches are not deduplicated. Storage is caller-owned and may grow exactly.
template<class Emit> inline unsigned ir_aircraft_select_parts(const char* const* model_names,unsigned node_count,
        bool explicit_block,const char* const* names,unsigned name_count,Emit& emit){
    if((node_count && !model_names) || (name_count && !names))return 2;
    for(unsigned i=0;i<name_count;++i){const char* needle=names[i];if(!needle)needle="";
        for(unsigned j=0;j<node_count;++j){const char* text=model_names[j];if(!text)text="";unsigned k=0;
            while(needle[k] && text[k]==needle[k])++k;
            if(needle[k] || (explicit_block && text[k]))continue;
            if(!emit(j))return 2;
        }
    }
    return 0;
}
}
