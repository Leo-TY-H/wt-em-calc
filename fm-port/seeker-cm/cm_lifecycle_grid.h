#pragma once
#include "response_math.h"
namespace wt_sensor {
// Logical form of the current32-byte node and16-byte native cell. Native cells
// carry a relative pool-pointer prefix; only head/tail are model state here.
struct alignas(16) CmSpatialNode {
    float xyz[3],radius;unsigned long long actor_key;int next_delta,prev_delta;
};
static_assert(sizeof(CmSpatialNode)==32,"Native shell-grid node");
struct CmSpatialCell {int head,tail;};
struct CmSpatialGrid {
    unsigned shift,mask,dimension;float span,max_radius;
    CmSpatialCell* cells;CmSpatialNode* nodes;unsigned node_count,node_capacity;
};
struct CmGridBinding {CmSpatialGrid* grid;unsigned index;unsigned long long actor_key;};
inline int cm_grid_word(const float& value){int word;__builtin_memcpy(&word,&value,4);return word;}
inline void cm_grid_word_store(float& value,unsigned word){__builtin_memcpy(&value,&word,4);}
inline unsigned cm_grid_mutations(const CmSpatialGrid& grid){return unsigned(cm_grid_word(grid.nodes[0].xyz[1]));}
inline void cm_grid_mutation(CmSpatialGrid& grid){cm_grid_word_store(grid.nodes[0].xyz[1],cm_grid_mutations(grid)+1u);}
inline int cm_grid_delta(unsigned a,unsigned b){unsigned bits=a-b;int value;__builtin_memcpy(&value,&bits,4);return value;}
inline unsigned cm_grid_coarse(float coordinate,unsigned shift){
    float floored=__builtin_floorf(coordinate);
    unsigned value=(floored>=-2147483648.f && floored<2147483648.f)?unsigned(static_cast<int>(floored)):0x80000000u;
    return shift<32?value>>shift:0u; // CVTTPS2DQ indefinite + PSRLD semantics.
}
inline unsigned cm_grid_cell_index(const CmSpatialGrid& grid,const float* position){
    return ((cm_grid_coarse(position[2],grid.shift)&grid.mask)<<4)+(cm_grid_coarse(position[0],grid.shift)&grid.mask);
}
inline bool cm_grid_storage(const CmSpatialGrid& g){return g.dimension==16 && g.mask<16 && g.cells && g.nodes && g.node_count>=1 && g.node_capacity>=g.node_count;}
//Final initialization in14036f688: the earlier constructor shift5 is replaced.
//Caller supplies backing storage for at least one node and256 cells; logical
//capacity starts at the native singleton sentinel, independently of backing.
inline bool cm_grid_initialize_projectiles(CmSpatialGrid& grid,CmSpatialNode* nodes,CmSpatialCell* cells){
    if(!nodes || !cells)return false;
    grid={11,15,16,30720.f,0.f,cells,nodes,1,1};
    __builtin_memset(cells,0,256*sizeof(CmSpatialCell));__builtin_memset(nodes,0,32);
    cm_grid_word_store(nodes[0].xyz[0],0xffffffffu);return true;
}
inline bool cm_grid_link_index(const CmSpatialGrid& g,unsigned current,int delta,unsigned& result){
    long long value=static_cast<long long>(current)+delta;
    if(value<0 || static_cast<unsigned long long>(value)>=g.node_count)return false;
    result=unsigned(value);return true;
}
//1403373f0..140337482. A detached live node retains its actor until freed;
//both links are rewritten to the sentinel, and mutation count increments.
inline bool cm_grid_unlink(CmSpatialGrid& grid,unsigned index,unsigned cell_index){
    if(!cm_grid_storage(grid) || !index || index>=grid.node_count || cell_index>=256)return false;
    auto& node=grid.nodes[index];auto& cell=grid.cells[cell_index];unsigned previous,next;
    if(!cm_grid_link_index(grid,index,node.prev_delta,previous) || !cm_grid_link_index(grid,index,node.next_delta,next))return false;
    if(previous)grid.nodes[previous].next_delta=cm_grid_delta(next,previous);else cell.head=int(next);
    if(next)grid.nodes[next].prev_delta=cm_grid_delta(previous,next);else cell.tail=int(previous);
    node.next_delta=node.prev_delta=cm_grid_delta(0,index);cm_grid_mutation(grid);return true;
}
//140337490..14033758b. Cell chains are ordered by node address/index, not
//by actor identity, creation time or most recent insertion.
inline bool cm_grid_insert(CmSpatialGrid& grid,unsigned index,unsigned cell_index){
    if(!cm_grid_storage(grid) || !index || index>=grid.node_count || cell_index>=256)return false;
    auto& cell=grid.cells[cell_index];auto& node=grid.nodes[index];int current=cell.head;unsigned steps=0;
    while(current){
        if(current<0 || unsigned(current)>=grid.node_count || ++steps>=grid.node_count)return false;
        if(index<unsigned(current)){
            unsigned previous;if(!cm_grid_link_index(grid,unsigned(current),grid.nodes[current].prev_delta,previous))return false;
            node.next_delta=cm_grid_delta(unsigned(current),index);node.prev_delta=cm_grid_delta(previous,index);
            if(previous)grid.nodes[previous].next_delta=cm_grid_delta(index,previous);else cell.head=int(index);
            grid.nodes[current].prev_delta=cm_grid_delta(index,unsigned(current));cm_grid_mutation(grid);return true;
        }
        unsigned next;if(!cm_grid_link_index(grid,unsigned(current),grid.nodes[current].next_delta,next))return false;current=int(next);
    }
    if(cell.tail<0 || unsigned(cell.tail)>=grid.node_count)return false;
    node.prev_delta=cm_grid_delta(unsigned(cell.tail),index);
    if(cell.tail)grid.nodes[cell.tail].next_delta=cm_grid_delta(index,unsigned(cell.tail));
    cell.tail=int(index);if(!cell.head)cell.head=int(index);
    cm_grid_mutation(grid);return true;
}
//The insertion routines rely on a new/moving node's next link already pointing
//to sentinel0. Bind/unlink below establish that exact native precondition.
inline bool cm_grid_update_node(CmSpatialGrid& grid,unsigned index,const float* position,float radius){
    if(!cm_grid_storage(grid) || !index || index>=grid.node_count)return false;
    auto& node=grid.nodes[index];unsigned old_x=cm_grid_coarse(node.xyz[0],grid.shift),old_z=cm_grid_coarse(node.xyz[2],grid.shift);
    unsigned new_x=cm_grid_coarse(position[0],grid.shift),new_z=cm_grid_coarse(position[2],grid.shift);
    grid.max_radius=smax(grid.max_radius,radius);
    //Compare unmasked coordinates even when periodic cell indices are equal.
    if(old_x!=new_x || old_z!=new_z){
        unsigned old_cell=((old_z&grid.mask)<<4)+(old_x&grid.mask),new_cell=((new_z&grid.mask)<<4)+(new_x&grid.mask);
        if(!cm_grid_unlink(grid,index,old_cell) || !cm_grid_insert(grid,index,new_cell))return false;
    }
    for(unsigned j=0;j<3;++j)node.xyz[j]=position[j];node.radius=radius;return true;
}
//1405f2e20..1405f2f63: periodic update keeps the old cached radius as a floor.
inline bool cm_grid_update_actor(CmGridBinding& binding,unsigned char active,const float* position,float cloud_radius){
    if(active!=1 || !binding.grid)return true;
    auto& grid=*binding.grid;if(!cm_grid_storage(grid) || !binding.index || binding.index>=grid.node_count)return false;
    float radius=smax(grid.nodes[binding.index].radius,cloud_radius);
    return cm_grid_update_node(grid,binding.index,position,radius);
}
//1405f11b0..1405f14e7. reserve(grid,capacity) supplies allocator storage and
//updates grid.nodes, leaving logical count intact. The native growth rule is
//retained separately from physical backing capacity. No node is silently lost.
template<class Storage> inline bool cm_grid_bind(CmGridBinding& binding,CmSpatialGrid* target,
        const float* position,float radius,Storage& storage){
    if(binding.grid==target){
        if(!target)return true;
        return cm_grid_update_node(*target,binding.index,position,radius);
    }
    if(binding.grid){
        auto& old=*binding.grid;if(!cm_grid_storage(old) || !binding.index || binding.index>=old.node_count)return false;
        auto& node=old.nodes[binding.index];unsigned cell=cm_grid_cell_index(old,node.xyz);
        if(!cm_grid_unlink(old,binding.index,cell))return false;
        cm_grid_word_store(node.xyz[0],unsigned(cm_grid_word(old.nodes[0].xyz[0])));
        cm_grid_word_store(old.nodes[0].xyz[0],binding.index);node.actor_key=0;binding.index=0;
    }
    binding.grid=target;if(!target)return true;
    if(!cm_grid_storage(*target) || !binding.actor_key)return false;
    auto& grid=*target;int free_head=cm_grid_word(grid.nodes[0].xyz[0]);unsigned index;
    if(free_head>=0){
        if(free_head==0 || unsigned(free_head)>=grid.node_count)return false;
        index=unsigned(free_head);cm_grid_word_store(grid.nodes[0].xyz[0],unsigned(cm_grid_word(grid.nodes[index].xyz[0])));
    }else{
        if(grid.node_capacity==grid.node_count){
            unsigned long long capacity=grid.node_capacity;
            unsigned wanted=unsigned(capacity?(capacity<=127?capacity*2:capacity+((capacity+1)>>1)):1);
            if(wanted<=grid.node_count || !storage.reserve(grid,wanted))return false;
            grid.node_capacity=wanted;
        }
        index=grid.node_count++;__builtin_memset(grid.nodes+index,0,32);
    }
    auto& node=grid.nodes[index];node.next_delta=node.prev_delta=cm_grid_delta(0,index);node.actor_key=binding.actor_key;binding.index=index;
    for(unsigned j=0;j<3;++j)node.xyz[j]=position[j];node.radius=radius;
    if(!cm_grid_insert(grid,index,cm_grid_cell_index(grid,position)))return false;
    //1405f1603 has reversed MAXSS operands compared with periodic update.
    grid.max_radius=smax(radius,grid.max_radius);return true;
}
inline float cm_grid_activation_radius(float caliber,float length,float cloud_radius){
    //1405f0469..1405f0483, on native source activation1405f03d0.
    return smax(smax(caliber,length)*.5f,cloud_radius);
}
//1405f2f70..1405f3364. The caller provides distinct scratch capacity >= old
//node_count; native code allocates this temporary once. Actor index updates
//occur in copy order via reindex(actor_key,index). Optional shrink storage has
//no effect on the retained node order or values.
template<class Storage> inline bool cm_grid_compact(CmSpatialGrid& grid,CmSpatialNode* scratch,
        unsigned scratch_capacity,Storage& storage){
    if(!cm_grid_storage(grid) || !scratch || scratch==grid.nodes || scratch_capacity<grid.node_count)return false;
    __builtin_memset(scratch,0,32);cm_grid_word_store(scratch[0].xyz[0],0xffffffffu);
    unsigned count=1;float maximum=0.f;
    for(unsigned cell_index=0;cell_index<256;++cell_index){
        auto& cell=grid.cells[cell_index];int current=cell.head;if(!current)continue;
        unsigned first=count,steps=0;cell.head=int(first);
        while(current){
            if(current<0 || unsigned(current)>=grid.node_count || !grid.nodes[current].actor_key || count>=scratch_capacity || ++steps>=grid.node_count)return false;
            unsigned next;if(!cm_grid_link_index(grid,unsigned(current),grid.nodes[current].next_delta,next))return false;
            storage.reindex(grid.nodes[current].actor_key,count);
            scratch[count]=grid.nodes[current];scratch[count].next_delta=1;scratch[count].prev_delta=-1;
            maximum=smax(maximum,scratch[count].radius);++count;current=int(next);
        }
        cell.tail=int(count-1);scratch[first].prev_delta=cm_grid_delta(0,first);scratch[count-1].next_delta=cm_grid_delta(0,count-1);
    }
    __builtin_memcpy(grid.nodes,scratch,count*32u);grid.node_count=count;
    if(grid.node_capacity!=count && !(count+count>grid.node_capacity)){
        if(storage.shrink(grid,count))grid.node_capacity=count;
    }
    grid.max_radius=maximum;return true;
}
//1405f29e5..1405f2cc9. Maintenance runs after all active-source updates. Counter
//threshold16 and fragmentation threshold(count>>3)+1 are native literals.
template<class Storage> inline bool cm_grid_maintain(CmSpatialGrid& grid,CmSpatialNode* scratch,
        unsigned scratch_capacity,Storage& storage,bool& compacted){
    compacted=false;if(!cm_grid_storage(grid))return false;
    if(cm_grid_word(grid.nodes[0].xyz[1])<16)return true;
    unsigned holes=0,fragmented=0;
    for(unsigned i=1;i<grid.node_count;++i){
        const auto& node=grid.nodes[i];if(!node.actor_key){++holes;continue;}
        unsigned next;if(!cm_grid_link_index(grid,i,node.next_delta,next))return false;
        if(node.next_delta!=1 && next!=0)++fragmented;
    }
    cm_grid_word_store(grid.nodes[0].xyz[1],0);unsigned threshold=(grid.node_count>>3)+1;
    if(fragmented>threshold || holes>threshold){compacted=true;return cm_grid_compact(grid,scratch,scratch_capacity,storage);}
    return true;
}
//1405f2cd0..1405f2e1c. Reset unbinds every retained actor in node-index order,
//then keeps only sentinel0. No deletion of actors is implied by grid reset.
template<class Storage> inline bool cm_grid_reset(CmSpatialGrid& grid,Storage& storage){
    if(!cm_grid_storage(grid))return false;
    for(unsigned c=0;c<256;++c){
        int at=grid.cells[c].head;unsigned steps=0;
        while(at){
            if(at<0 || unsigned(at)>=grid.node_count || ++steps>=grid.node_count)return false;
            unsigned next;if(!cm_grid_link_index(grid,unsigned(at),grid.nodes[at].next_delta,next))return false;
            grid.nodes[at].next_delta=grid.nodes[at].prev_delta=cm_grid_delta(0,unsigned(at));at=int(next);
        }
        grid.cells[c]={0,0};
    }
    grid.max_radius=0.f;
    for(unsigned index=1;index<grid.node_count;++index)if(grid.nodes[index].actor_key)storage.unbind(grid.nodes[index].actor_key);
    grid.node_count=1;
    if(grid.node_capacity!=1 && storage.shrink(grid,1))grid.node_capacity=1;
    cm_grid_word_store(grid.nodes[0].xyz[0],0xffffffffu);cm_grid_word_store(grid.nodes[0].xyz[1],0);return true;
}
}
