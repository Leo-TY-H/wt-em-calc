#pragma once
// Aircraft-side countermeasure core (specs/stage2-core-design.md). The state is the game's
// own objects in one memory image (tools/cm_unit_image.py); the routines are the game's own,
// lowered to C++ (tools/gun_lift.py). Written by hand here: the key and control-record rules
// (CoreControls), the order of the tick, and the answers at the boundary (service).
// Include gun_lowered.cpp after this header in the same translation unit.
#include "cm_core.h"
#include "cm_layout.h"
#include "gun_services.h"
#include "../weapon_random.h"
namespace wt_sensor { namespace gun_lift { unsigned append_constants(Region*,unsigned); } } // generated
namespace wt_cm_core {
using wt_sensor::radar_lift::Machine;using wt_sensor::radar_lift::Region;using wt_sensor::radar_lift::Vector;
using U64=unsigned long long;using U8=unsigned char;
#pragma pack(push,1)
struct EnginePose {double position[3];float attitude[4];double velocity[3];double rates[3];}; // FM+1558 (40 bytes), +15b0, +15e0
struct DecoyRow {                                      // scene packet, one live decoy
    unsigned id;unsigned char property,gun;unsigned short reserved;  // property: 1-based index into the image's type list
    float birth,lifetime,position[3],attitude[4],velocity[3],cloud_radius;
};
#pragma pack(pop)
enum : int {kDependencyRoutine=3,kDependencyImage=4,kDependencyHeap=5};
struct Engine {
    U8 block[layout::size];U8 page_data[layout::page_capacity][0x1000];
    Region regions[1+layout::page_capacity+256];unsigned region_count,page_end;  // block, pages, constants of the executable
    Machine machine;CoreControls controls;
    CmSelectorGun guns[layout::gun_capacity];InventoryGroup groups[layout::gun_capacity][2];
    CmSelectorGun* pointers[layout::gun_capacity];unsigned gun_count,flat[layout::gun_capacity];
    unsigned char chaff_set[layout::gun_capacity][2];  // weight of chaff per group; flares are the rest
    CmSelectorEntry entries[kMaxSelection];unsigned char group_indices[kMaxGroups];
    EnginePose previous;bool posed;unsigned tick,live_high,next_id;unsigned ids[layout::scene_capacity];unsigned char from[layout::scene_capacity],current_gun;
    U64 free_blocks[512];unsigned free_count;U64 heap_used;bool fused;
    float now;int status;U64 fault,unknown;  // where a run stopped, and the unanswered call if that was why
    // Record of requests the selector made this tick: gun, groups (or 0), requested count.
    struct Request {unsigned char gun,groups,index[2];int requested;} requests[kMaxSelection];unsigned request_count;

    U64 rd(U64 a,unsigned n){return machine.read(a,n);}
    void wr(U64 a,U64 v,unsigned n){machine.write(a,v,n);}
    float rf(U64 a){float v;unsigned b=unsigned(machine.read(a,4));__builtin_memcpy(&v,&b,4);return v;}
    void wf(U64 a,float v){unsigned b;__builtin_memcpy(&b,&v,4);machine.write(a,b,4);}
    void wd(U64 a,double v){U64 b;__builtin_memcpy(&b,&v,8);machine.write(a,b,8);}
    int fail(int code){if(!status)status=code;return status;}

    // Runs one lowered routine from a clean register state.
    bool call(U64 routine,U64 rcx,U64 rdx=0,U64 r8=0,U64 r9=0){
        for(unsigned r=0;r<16;++r){machine.g[r]=0;machine.x[r]=Vector{};}
        machine.carry=machine.zero=machine.sign=machine.overflow=false;
        machine.g[1]=rcx;machine.g[2]=rdx;machine.g[8]=r8;machine.g[9]=r9;
        machine.g[4]=layout::stack+layout::stack_size-0x2000;machine.write(machine.g[4],0x3000f0000ull,8);
        bool known=false,ok=wt_sensor::gun_lift::lowered(machine,routine,known);
        if(!known || !ok || machine.failed){if(!fault)fault=wt_sensor::gun_lift::stop_address?wt_sensor::gun_lift::stop_address:routine;fail(kDependencyRoutine);return false;}
        return true;
    }
    U64 stack_argument(unsigned index)const{return layout::stack+layout::stack_size-0x2000+0x28+8*index;} // 0 = fifth argument

    // ---- start
    void reset(){
        for(auto& b:block)b=0;regions[0]=Region{layout::base,block,layout::size,true};region_count=1;
        machine=Machine{};machine.regions=regions;machine.region_count=1;machine.instruction_limit=0;
        machine.near_data=block;machine.near_base=layout::base;machine.near_size=layout::size-16;
        controls=CoreControls{};gun_count=0;posed=false;tick=0;live_high=0;next_id=1;free_count=0;heap_used=0;
        fused=false;now=0.f;current_gun=0;status=0;fault=0;unknown=0;request_count=0;previous=EnginePose{};
        wt_sensor::gun_lift::stop_address=0;wt_sensor::gun_lift::thread_block=layout::thread;
    }
    U8* page(U64 address){
        U64 base=address&~0xfffull;for(unsigned j=1;j<region_count;++j)if(regions[j].base==base)return regions[j].data;
        if(region_count>layout::page_capacity)return nullptr;
        U8* data=page_data[region_count-1];for(unsigned j=0;j<0x1000;++j)data[j]=0;
        regions[region_count++]=Region{base,data,0x1000,true};machine.region_count=region_count;return data;
    }
    // `image` is a .cmi file. Returns the bytes used by the memory part, or 0.
    unsigned load(const U8* image,unsigned n){
        reset();if(n<8 || image[0]!='C' || image[1]!='M' || image[2]!='I' || image[3]!='1')return 0;
        unsigned at=4;
        while(at+12<=n){
            U64 address;unsigned size;__builtin_memcpy(&address,image+at,8);__builtin_memcpy(&size,image+at+8,4);at+=12;
            if(!size)return seal()?at:0;
            if(size>n-at)return 0;
            if(address>=layout::base && address<layout::base+layout::size){
                if(size>layout::base+layout::size-address)return 0;
                __builtin_memcpy(block+unsigned(address-layout::base),image+at,size);
            }else{U8* p=page(address);unsigned offset=unsigned(address&0xfff);if(!p || offset+size>0x1000)return 0;__builtin_memcpy(p+offset,image+at,size);}
            at+=size;
        }
        return 0;
    }
    bool seal(){
        page_end=region_count;
        unsigned n=wt_sensor::gun_lift::append_constants(regions+region_count,unsigned(sizeof regions/sizeof regions[0])-region_count);
        region_count+=n;machine.region_count=region_count;return n!=0;
    }
    // One dispenser's load: counts of its ammunition groups, and which of them are chaff.
    void set_gun(unsigned index,unsigned flat_index,int first,int second,unsigned char chaff_first,unsigned char chaff_second){
        U64 p=layout::params+0x1000*index;
        wr(p+0x130,unsigned(first),4);wr(p+0x134,unsigned(first),4);
        if(rd(p+0xa8,4)>1){wr(p+0x1d0,unsigned(second),4);wr(p+0x1d4,unsigned(second),4);}
        flat[index]=flat_index;chaff_set[index][0]=chaff_first;chaff_set[index][1]=chaff_second;
        if(index>=gun_count)gun_count=index+1;
    }
    void start(unsigned shared_random,unsigned unit_id,float start_time){
        wr(layout::shared_random,shared_random,4);wr(layout::owner+8,unit_id,2);now=start_time;
        for(unsigned j=0;j<gun_count;++j)pointers[j]=&guns[j];
    }

    // ---- what the selector reads, from the image
    void view(unsigned j){
        U64 g=layout::gun+0x1000*j,p=layout::params+0x1000*j;auto& s=guns[j];unsigned n=unsigned(rd(p+0xa8,4));if(n>2)n=2;
        for(unsigned k=0;k<n;++k){
            unsigned char c=chaff_set[j][k];    // 2: the pattern holds both kinds
            groups[j][k]=InventoryGroup{int(rd(p+0x134+0xa0*k,4)),c!=1?1:0,c?1:0,{true,static_cast<unsigned char>(k),0.f}};
        }
        s.key=flat[j];s.vtable_key=rd(g,8);
        s.inventory=InventoryGun{true,true,false,static_cast<unsigned char>(rd(p+0x1a,1)),static_cast<unsigned char>(rd(p+0x1b,1)),
            unsigned(rd(layout::owner+0x90,4)),unsigned(rd(layout::owner+0x94,4)),false,false,int(rd(layout::owner+0x3258,4)),
            static_cast<short>(rd(g+0x2c0,2)),n,groups[j]};
        s.selected62c=static_cast<unsigned char>(rd(g+0x62c,1));s.pending528=static_cast<unsigned char>(rd(g+0x528,1));
        s.external4c8=static_cast<unsigned char>(rd(p+0x4c8,1));s.separate4c9=static_cast<unsigned char>(rd(p+0x4c9,1));
        s.realistic4ca=static_cast<unsigned char>(rd(p+0x4ca,1));s.salvo4cc=int(rd(p+0x4cc,4));s.kind14=14;
        s.field298=rf(g+0x298);s.field29c=rf(g+0x29c);s.pylon2a4=static_cast<short>(rd(g+0x2a4,2));
        s.block2e2=static_cast<unsigned char>(rd(g+0x2e2,1));s.mask2e4=static_cast<unsigned char>(rd(g+0x2e4,1));
        s.pylon_table_present=false;s.pylon_first_types=nullptr;s.pylon_count=0;
    }
    void request_stack(){
        // dt, now, force=0 behind the four register arguments (14148f71a..14148f743)
        wr(stack_argument(0),0,8);wr(stack_argument(1),0,8);wr(stack_argument(2),0,8);
        wf(stack_argument(0),rf(layout::fm+0x4ea8));wf(stack_argument(1),now);
    }
    bool damage_14144d6d0(CmSelectorGun&,bool& damaged){damaged=false;return true;}
    bool reserve_selection(CmSelectorBuffer& b,unsigned wanted){if(wanted>kMaxSelection)return false;b.entries=entries;b.storage_capacity=kMaxSelection;return true;}
    void release_selection(CmSelectorBuffer&){}
    bool owner_pose_slot88(){return true;}
    void no_launchers_1419bb2a0(int,int,int){}
    bool set_count_slot_e0(CmSelectorGun&,int){return false;}
    bool category_counter_141489850(unsigned){return false;}
    bool fm_fire_143270c90(){return false;}
    bool selection_event_1430cbd30(){return true;}
    bool warning_after_attempt(CmSelectorGun*const*,unsigned,int){return true;}
    bool note(const Request& r){if(request_count<kMaxSelection)requests[request_count++]=r;return true;}
    bool admit_slot120(CmSelectorGun& s,int requested,float,float,float,bool){
        unsigned j=unsigned(&s-guns);request_stack();note(Request{static_cast<unsigned char>(j),0,{0,0},requested});
        bool ok=call(0x1413e18f0ull,layout::gun+0x1000*j,unsigned(requested),0,layout::weapons+0x2d0);view(j);return ok;
    }
    bool queue_1413e13d0(CmSelectorGun& s,const unsigned char* indices,unsigned n,float,float,float,bool){
        unsigned j=unsigned(&s-guns);U64 list=layout::args+0x800;if(n>2)return false;
        wr(list,n,4);Request r{static_cast<unsigned char>(j),static_cast<unsigned char>(n),{0,0},0};
        for(unsigned k=0;k<n;++k){wr(list+4+k,indices[k],1);r.index[k]=indices[k];}
        request_stack();note(r);bool ok=call(0x1413e13d0ull,layout::gun+0x1000*j,list,0,layout::weapons+0x2d0);view(j);return ok;
    }

    // ---- one tick (design section 3)
    // key_bits: bit 0 flare key, bit 1 chaff key. pose: the flight model after this tick's step.
    int step(unsigned key_bits,const EnginePose& pose,float tick_time,double world_time){
        if(status)return status;
        ++tick;now=tick_time;request_count=0;machine.instructions=0;
        if(!posed){previous=pose;posed=true;}
        wd(layout::world+0x2e0,world_time);wr(layout::deferred_count,0,4);
        write_pose(pose);
        controls.input(key_bits&1u,key_bits&2u);controls.record_and_commit();
        CmControlRequest request=cm_countermeasure_control_request(0,controls);
        if(request.active && gun_count){
            unsigned first,second;cm_countermeasure_effective_masks(request.mask,controls,first,second);
            CmSelectorInputs in{};in.first_mask=first;in.second_mask=second;in.salvo3628=0;in.selected_mismatch_override=false;
            in.delta=rf(layout::fm+0x4ea8);in.now=now;
            CmSelectorWorld world{};world.mode35=1;world.player_event100=true;  // realistic rules
            CmSelectorBuffer buffer{entries,0,0,kMaxSelection,group_indices,kMaxGroups};
            for(unsigned j=0;j<gun_count;++j)view(j);
            if(!cm_select_countermeasures(pointers,gun_count,in,world,buffer,*this))return fail(kDependencySelector);
        }
        for(unsigned j=0;j<gun_count;++j)if(!update_gun(j))return status;
        move_decoys();previous=pose;return status;
    }
    void write_pose(const EnginePose& pose){
        for(unsigned j=0;j<3;++j){
            wd(layout::args+8*j,previous.position[j]);wd(layout::args+0x40+8*j,pose.position[j]);
            wf(layout::args+0x80+4*j,float(previous.velocity[j]));wf(layout::args+0xa0+4*j,float(pose.velocity[j]));
            wd(layout::fm+0x15b0+8*j,pose.velocity[j]);wd(layout::fm+0x15e0+8*j,pose.rates[j]);wd(layout::fm+0x8870+8*j,pose.rates[j]);
        }
        for(unsigned j=0;j<4;++j){wf(layout::args+0x18+4*j,previous.attitude[j]);wf(layout::args+0x58+4*j,pose.attitude[j]);}
    }
    // Aircraft weapon loop 140e48056..140e48182, for the dispensers of the flat array.
    bool update_gun(unsigned j){
        current_gun=static_cast<unsigned char>(j);float native_step=rf(layout::fm+0x4ea8);
        auto random=aircraft_weapon_random(now,native_step,unsigned(rd(layout::owner+8,2)),flat[j],rf(layout::owner+0x1030));
        wr(layout::args+0xc0,random.seed,4);
        wr(stack_argument(0),layout::args+0xa0,8);wr(stack_argument(1),layout::weapons+0x2d0,8);
        wr(stack_argument(2),0,8);wf(stack_argument(2),native_step);wr(stack_argument(3),random.gate,8);
        wr(stack_argument(4),0,8);wf(stack_argument(4),now);wr(stack_argument(5),layout::args+0xc0,8);
        wr(stack_argument(6),1,8);wr(stack_argument(7),0,8);wf(stack_argument(7),1.f);
        return call(0x1413e34d0ull,layout::gun+0x1000*j,layout::args,layout::args+0x40,layout::args+0x80);
    }
    void move_decoys(){
        if(!live_high)return;
        wr(layout::chunk+4,live_high,4);wf(layout::time,now);wr(layout::publish_count,0,8);
        call(0x140308040ull,layout::captures_holder,layout::chunk);
        while(live_high && !rd(layout::active+live_high-1,1))--live_high;
    }

    // ---- the scene as the rest of the simulator sees it
    unsigned scene(DecoyRow* out,unsigned capacity){
        unsigned n=0;
        for(unsigned j=0;j<live_high;++j){
            if(!rd(layout::active+j,1))continue;if(n==capacity)break;
            U64 r=rd(layout::rows+8*j,8);DecoyRow& d=out[n++];U64 props=rd(r+0x750,8);
            d.id=ids[j];d.property=static_cast<unsigned char>((props-layout::decoy)/0xc00+1);d.gun=from[j];d.reserved=0;
            d.birth=rf(r+0x384);d.lifetime=rf(r+0x75c);d.cloud_radius=rf(r+0x374);
            for(unsigned k=0;k<3;++k){d.position[k]=rf(r+0x244+4*k);d.velocity[k]=rf(r+0x260+4*k);}
            for(unsigned k=0;k<4;++k)d.attitude[k]=rf(r+0x250+4*k);
        }
        return n;
    }
    // What the dispensers add to the aircraft, as the collector 1431a06f0 asks for it: one
    // 36-byte row per dispenser (mass at 0, position at 14/18/1c, word ff00 at 20), and the sum
    // of their drag coefficients. Valid between ticks.
    unsigned mass_rows(U8* out,float& drag){
        drag=0.f;
        for(unsigned j=0;j<gun_count;++j){
            U8* row=out+36*j;for(unsigned k=0;k<36;++k)row[k]=0;
            U64 position=layout::stack+0x100;   // scratch outside the digest
            if(!call(0x1413ef750ull,layout::gun+0x1000*j,position))return 0;
            float mass=machine.x[0].f(0);__builtin_memcpy(row,&mass,4);
            for(unsigned k=0;k<3;++k){float v=rf(position+4*k);__builtin_memcpy(row+0x14+4*k,&v,4);}
            row[0x21]=0xff;
            if(!call(0x1413ef900ull,layout::gun+0x1000*j))return 0;
            drag+=machine.x[0].f(0);
        }
        return gun_count;
    }
    int remaining(unsigned gun_index,unsigned group){return int(rd(layout::params+0x1000*gun_index+0x134+0xa0*group,4));}
    U64 digest(){
        // FNV-1a over 8-byte words of all state: objects, heap in use, image pages, controls
        U64 h=0xcbf29ce484222325ull;auto add=[&](const U8* p,unsigned n){for(unsigned j=0;j+8<=n;j+=8){U64 v;__builtin_memcpy(&v,p+j,8);h=(h^v)*0x100000001b3ull;}};
        add(block,unsigned(layout::stack-layout::base));add(block+unsigned(layout::heap-layout::base),unsigned(heap_used));
        for(unsigned j=1;j<page_end;++j)add(regions[j].data,0x1000);
        unsigned long long c[3];__builtin_memcpy(c,&controls,24);add(reinterpret_cast<const U8*>(c),24);
        return h;
    }

    // ---- boundary services
    bool allocate(U64 size){
        size=(size+15)&~15ull;U64 p;
        if(size==layout::decoy_size && free_count)p=free_blocks[--free_count];
        else{if(size>layout::heap_size-heap_used){fail(kDependencyHeap);return false;}p=layout::heap+heap_used;heap_used+=size;}
        for(U64 j=0;j<size;j+=8)wr(p+j,0,8);machine.g[0]=p;return true;
    }
    bool add_decoy(U64 rocket){
        for(unsigned j=0;j<layout::scene_capacity;++j)if(!rd(layout::active+j,1)){
            wr(layout::rows+8*j,rocket,8);wr(layout::active+j,1,1);ids[j]=next_id++;from[j]=current_gun;if(j>=live_high)live_high=j+1;return true;}
        fail(kDependencyHeap);return false;
    }
    bool drop_decoy(U64 rocket){
        for(unsigned j=0;j<live_high;++j)if(rd(layout::active+j,1) && rd(layout::rows+8*j,8)==rocket){
            wr(layout::active+j,0,1);if(free_count<512)free_blocks[free_count++]=rocket;return true;}
        return false;
    }
    bool serve(U64 target,U64 site){
        Machine& m=machine;bool known=false,ok=wt_sensor::gun_lift::math_service(m,target,fused,known);if(known)return ok;
        auto answer=[&](U64 a,float x){m.g[0]=a;m.x[0]=Vector{};m.x[0].f(0,x);return !m.failed;};
        switch(target){
        case 0x3000f0118ull:return allocate(m.g[2]);                                // class allocator, slot +18
        case 0x146c07c2cull:return allocate(m.g[1]);                                // operator new
        case 0x146c78a90ull:m.g[0]=m.g[1];return wt_sensor::gun_lift::fill_bytes(m,m.g[1],m.g[2],m.g[8]);
        case 0x146c783f0ull:m.g[0]=m.g[1];return wt_sensor::gun_lift::move_bytes(m,m.g[1],m.g[2],m.g[8]);
        case 0x1431017f0ull:{                                                       // the launch event, delivered at once (1405f07f0)
            m.g[1]=layout::owner;m.g[2]=m.g[8]+8;m.push(site+5);bool found=false;return wt_sensor::gun_lift::lowered(m,0x141000790ull,found);}
        case 0x1405ee490ull:{U64 w=m.g[2];if(!add_decoy(rd(w,8)))return false;wr(w+0x10,1,1);return answer(0,0.f);}
        case 0x1405eeaf0ull:case 0x1405ee9f0ull:return drop_decoy(m.g[1]) && answer(0,0.f);
        case 0x1403b93b0ull:return answer(0,1.f);                                   // reload factor of an undamaged weapon
        case 0x1403b5cf0ull:return answer(0xffffffffull,0.f);                       // no loaded-round component
        case 0x140fba740ull:return answer(0,-1e10f);                                // no water
        // No entity component says the weapon is damaged or jammed, and an aircraft has no
        // ammunition stowage to take the next round from (ammo_stowage__weaponAmmoCount).
        case 0x1403b63a0ull:
        case 0x1403b7cd0ull:case 0x1403b82c0ull:
        // Presentation, sound, script events, profiler, log, and the collision query, which a
        // countermeasure's properties exclude from any effect on it (current-cm-collision.md).
        case 0x1430d6670ull:case 0x14166e130ull:case 0x1430e72a0ull:case 0x141c67480ull:case 0x141c67540ull:
        case 0x141416f00ull:case 0x141017bb0ull:case 0x143270c90ull:case 0x1430cbd30ull:case 0x1430d45a0ull:
        case 0x143386740ull:case 0x141663630ull:case 0x140fdea70ull:case 0x14166db30ull:case 0x14031c2e0ull:
        case 0x1402fde40ull:case 0x14143d510ull:case 0x144103ae0ull:case 0x141110570ull:case 0ull:
            return answer(0,0.f);
        default:fault=site;unknown=target;fail(kDependencyRoutine);m.failed=true;return false;
        }
    }
};
}
