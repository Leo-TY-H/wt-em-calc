#pragma once
#include "countermeasure_inventory.h"
namespace wt_sensor {
struct GeometryTreeState {unsigned short count;int valid_through;u32 generation;};
// GeomNodeTree 1434006e0..143400a4f. Column-major 4x4 storage; the native
// affine product uses only the first three local components of each column.
// Parent/local/world arrays must be valid native tree storage. No frame flips.
inline void geometry_node_product(const float* p,const float* local,float* result,bool last){
    for(unsigned col=0;col<3;++col)for(unsigned row=0;row<4;++row)
        result[col*4+row]=p[8+row]*local[col*4+2]+(p[4+row]*local[col*4+1]+p[row]*local[col*4]);
    for(unsigned row=0;row<4;++row){
        float a=p[row]*local[12]+p[12+row];
        float b=p[8+row]*local[14]+p[4+row]*local[13];
        result[12+row]=last?b+a:a+b;
    }
}
inline void geometry_update(GeometryTreeState& state,const float* local,
                            const unsigned short* parents,float* world,u32 requested){
    int previous=state.valid_through,next=add_word(previous,1);
    unsigned count=state.count;
    if(!count || next>=int(count))return;
    state.generation+=1u;if(!state.generation)state.generation=1;
    unsigned parent_index;float parent[16];
    if(previous>=0){
        parent_index=parents[unsigned(previous)+1];
        __builtin_memcpy(parent,world+16*parent_index,64);
    }else{
        __builtin_memcpy(parent,local,64);__builtin_memcpy(world,local,64);
        state.valid_through=0;if(count==1)return;
        previous=0;parent_index=0;
    }
    unsigned limit=requested&0xffffu;if(limit==0xffffu)limit=0;
    unsigned last=limit<count?limit:count-1;
    if(int(last)<=previous)return;
    for(unsigned node=unsigned(previous)+1;node<=last;++node){
        float result[16];geometry_node_product(parent,local+16*node,result,node==last);
        __builtin_memcpy(world+16*node,result,64);
        if(node<last){
            unsigned following=parents[node+1];
            if(following==node)__builtin_memcpy(parent,result,64);
            else if(following!=parent_index)__builtin_memcpy(parent,world+16*following,64);
            parent_index=following;
        }
    }
    state.valid_through=int(last);
}
}
