#pragma once
#include "ir_world_sources.h"
#include "cm_lifecycle_grid.h"
namespace wt_sensor {
struct IrWorldBounds {float low[3],high[3];};
inline bool ir_world_negative(float x){unsigned bits;__builtin_memcpy(&bits,&x,4);return bits>>31;}
inline float ir_world_simd_dot(const float* a,const float* b){return a[1]*b[1]+(a[2]*b[2]+a[0]*b[0]);}
// Exact AABB construction at1405fb7c5..1405fb925. The sign tests implement
// BLENDVPS, including signed zero; they are not relational approximations.
inline IrWorldBounds ir_world_query_bounds(const IrSceneQuery& q){
    IrWorldBounds result;float norm=__builtin_sqrtf(ir_world_simd_dot(q.axis,q.axis));
    if(!(q.cosine>0.f) || !(norm>=3.99999987306209e-19f)){
        float radius=50.f+q.maximum;
        for(unsigned j=0;j<3;++j){result.low[j]=q.origin[j]-radius;result.high[j]=radius+q.origin[j];}
        return result;
    }
    float inv=1.f/norm,sine=__builtin_sqrtf(smax(1.f-q.cosine*q.cosine,0.f));
    float minimum=smax(0.f,q.minimum);
    for(unsigned j=0;j<3;++j){
        float n=q.axis[j]*inv,spread=__builtin_sqrtf(smax(0.f,1.f-n*n))*sine,center=n*q.cosine;
        float upper=ir_world_negative(n-q.cosine)?spread+center:1.f;
        float lower=ir_world_negative(-(q.cosine+n))?center-spread:-1.f;
        float upper_distance=ir_world_negative(upper)?minimum:q.maximum;
        float lower_distance=ir_world_negative(-lower)?minimum:q.maximum;
        result.high[j]=(50.f+q.origin[j])+upper_distance*upper;
        result.low[j]=(q.origin[j]+-50.f)+lower_distance*lower;
    }
    return result;
}
inline bool ir_world_node_geometry(const CmSpatialNode& node,const IrSceneQuery& q){
    float d[3];for(unsigned j=0;j<3;++j)d[j]=node.xyz[j]-q.origin[j];
    float squared=ir_world_simd_dot(d,d),minimum=smax(-50.f+q.minimum,0.f),maximum=50.f+q.maximum;
    if(!(squared>=minimum*minimum) || squared>__builtin_fabsf(maximum)*maximum)return false;
    float dot=ir_world_simd_dot(d,q.axis),radius=node.radius+50.f;
    float gate=smin((__builtin_fabsf(q.cosine)*q.cosine)*squared,squared-radius*radius)*ir_world_simd_dot(q.axis,q.axis);
    // MAXPS(-dot,dot), not ABSPS: preserve its second-operand zero/NaN behavior.
    return smax(-dot,dot)*dot>=gate;
}
struct IrWorldVector {IrWorldSource* data;unsigned count,capacity;};
struct IrWorldGridServices {
    IrWorldSourceServices sources;
    const CmSpatialGrid *air,*ground,*projectiles;
    // Returns actual node actor, not a sorted/reconstructed pose query.
    unsigned (*actor)(void*,unsigned long long,IrWorldSource&);
    unsigned (*reserve)(void*,IrWorldVector&,unsigned);
    // The optional TLS+128 source bypasses normal registry/grid enumeration.
    const IrWorldSource* override_source;
    unsigned (*override_extent)(void*,const IrWorldSource&,float*);
    unsigned (*override_position)(void*,const IrWorldSource&,float,float*);
};
inline unsigned ir_world_append(const IrWorldSource& source,IrWorldVector& out,const IrWorldGridServices& s){
    if(out.count>out.capacity || (out.capacity && !out.data))return 2;
    if(out.count==out.capacity){
        unsigned capacity=out.capacity?out.capacity<0x200?out.capacity*2:out.capacity+((out.capacity+1)>>1):2;
        if(capacity<=out.capacity || !s.reserve || s.reserve(s.sources.context,out,capacity) || out.capacity<capacity || !out.data)return 2;
    }
    out.data[out.count++]=source;return 0;
}
inline bool ir_world_prefix_contains(const IrWorldVector& out,unsigned prefix,unsigned long long source_key){
    for(unsigned j=0;j<prefix;++j)if(out.data[j].source_key==source_key)return true;return false;
}
struct IrWorldCellRange {unsigned x0,z0,x1,z1;};
inline IrWorldCellRange ir_world_cell_range(const CmSpatialGrid& g,const IrWorldBounds& b){
    float x0=b.low[0]-g.max_radius,z0=b.low[2]-g.max_radius;
    float x1=g.max_radius+b.high[0],z1=g.max_radius+b.high[2];
    IrWorldCellRange r{cm_grid_coarse(x0,g.shift)&g.mask,cm_grid_coarse(z0,g.shift)&g.mask,
                      cm_grid_coarse(x1,g.shift)&g.mask,cm_grid_coarse(z1,g.shift)&g.mask};
    if(g.span<=x1-x0){r.x0=0;r.x1=g.mask;}if(g.span<=z1-z0){r.z0=0;r.z1=g.mask;}return r;
}
inline unsigned ir_world_visit_grid(const CmSpatialGrid* grid,bool projectile,unsigned projectile_mask,
        const IrSceneQuery& q,const IrWorldBounds& bounds,const IrWorldUnit* observer,
        unsigned prefix,IrWorldVector& out,const IrWorldGridServices& s){
    if(!grid || !grid->cells || !grid->nodes || grid->node_count<1 || grid->node_capacity<grid->node_count ||
       grid->dimension!=(projectile?16u:32u) || grid->mask!=grid->dimension-1 || !s.actor)return 2;
    const auto& g=*grid;auto range=ir_world_cell_range(g,bounds);unsigned z=range.z0;
    for(unsigned row=0;row<g.dimension;++row){unsigned x=range.x0;
        for(unsigned column=0;column<g.dimension;++column){
            int index=g.cells[z*g.dimension+x].head;unsigned visits=0;
            while(index){
                if(index<0 || unsigned(index)>=g.node_count || ++visits>=g.node_count)return 2;
                const auto& node=g.nodes[index];
                if(ir_world_node_geometry(node,q)){
                    IrWorldSource source;if(s.actor(s.sources.context,node.actor_key,source))return 2;
                    bool eligible=false;
                    if(projectile){
                        if(!source.projectile)return 2;const auto& p=*source.projectile;
                        bool kind=(projectile_mask>>(p.kind4c&31)&1)!=0;
                        if(kind && (q.family!=2 || p.flag149==1) &&
                           (q.family-5u>=3 || !(q.option13&1) || p.flag14a==1) &&
                           !ir_world_prefix_contains(out,prefix,source.source_key)){
                            if(ir_world_projectile_eligible(p,observer,q,s.sources,eligible))return 2;
                        }
                    }else{
                        if(!source.unit)return 2;const auto& u=*source.unit;
                        if(q.context_identity!=(u.identity&0x7ffu) && !ir_world_prefix_contains(out,prefix,source.source_key)){
                            if(ir_world_unit_eligible(u,observer,q,true,s.sources,eligible))return 2;
                        }
                    }
                    if(eligible && ir_world_append(source,out,s))return 2;
                }
                unsigned next;if(!cm_grid_link_index(g,unsigned(index),node.next_delta,next))return 2;index=int(next);
            }
            if(x==range.x1)break;x=(x+1)&g.mask;
        }
        if(z==range.z1)break;z=(z+1)&g.mask;
    }
    return 0;
}
// 1405fb4f0. Output may already contain a prefix; only that original prefix
// participates in native deduplication. Newly appended entries remain ordered.
inline unsigned ir_world_enumerate(const IrSceneQuery& q,IrWorldVector& out,const IrWorldGridServices& s){
    if(out.count>out.capacity || (out.count && !out.data))return 2;
    if(s.override_source){
        if(!s.override_extent || !s.override_position)return 2;float bounds[6],position[3];
        if(s.override_extent(s.sources.context,*s.override_source,bounds) ||
           s.override_position(s.sources.context,*s.override_source,q.time,position))return 2;
        float d[3];for(unsigned j=0;j<3;++j)d[j]=position[j]-q.origin[j];
        float squared=(d[2]*d[2]+d[1]*d[1])+d[0]*d[0];
        if(!(squared>=__builtin_fabsf(q.minimum)*q.minimum) || squared>__builtin_fabsf(q.maximum)*q.maximum)return 0;
        float extent[3];for(unsigned j=0;j<3;++j)extent[j]=bounds[j+3]-bounds[j];
        float size=((extent[2]*extent[2]+extent[1]*extent[1])+extent[0]*extent[0])*-0.25f;
        float dot=d[2]*q.axis[2]+(d[1]*q.axis[1]+d[0]*q.axis[0]);
        float norm=q.axis[2]*q.axis[2]+(q.axis[1]*q.axis[1]+q.axis[0]*q.axis[0]);
        float gate=smin((__builtin_fabsf(q.cosine)*q.cosine)*squared,size+squared)*norm;
        return __builtin_fabsf(dot)*dot>=gate?ir_world_append(*s.override_source,out,s):0;
    }
    const IrWorldUnit* observer=nullptr;if(!s.sources.unit || s.sources.unit(s.sources.context,q.context_identity,observer))return 2;
    unsigned prefix=out.count;auto bounds=ir_world_query_bounds(q);
    if((q.selection_flags&2) && ir_world_visit_grid(s.air,false,0,q,bounds,observer,prefix,out,s))return 2;
    if((q.selection_flags&0x1c) && ir_world_visit_grid(s.ground,false,0,q,bounds,observer,prefix,out,s))return 2;
    unsigned projectile_mask=(q.selection_flags>>3)&0x10;
    if(q.family-5u>=3){unsigned ordinary=(q.selection_flags>>2)&8;
        projectile_mask=q.family==2?ordinary:projectile_mask|ordinary|((q.selection_flags>>4)&4);
    }
    return projectile_mask?ir_world_visit_grid(s.projectiles,true,projectile_mask,q,bounds,observer,prefix,out,s):0;
}
}
