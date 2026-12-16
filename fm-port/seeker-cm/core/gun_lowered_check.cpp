// Runs the lowered per-gun update on a memory dump written by tools/gun_explore.py --dump
// and writes the final memory and the service calls, for comparison with the emulated
// original (tools/gun_lowered_compare.py). Services answer as the exploration does:
// result 0, except the allocator, which is the same bump allocation.
#include "gun_services.h"
#include "gun_lowered.cpp"
#include <cstdio>
#include <cstdlib>
#include <vector>
namespace wt_sensor { namespace gun_lift {
static std::vector<std::pair<U64,U64>> calls;static U64 heap_base=0x300070000ull,heap_used=0;
bool service(Machine& m,U64 target,U64 site){
    calls.push_back({site,target});
    if(target==0x146c07c2cull){U64 size=(m.g[1]+15)&~15ull;m.g[0]=heap_base+heap_used;heap_used+=size;return true;}
    {bool known=false,ok=math_service(m,target,false,known);if(known)return ok;}
    if(target==0x1431017f0ull){
        // event send (manager, entity, message): on_shell_launched_es 1405f07f0 hands the event
        // after its 8-byte header to the owner's method 141000790, synchronously
        m.g[1]=0x300020000ull;m.g[2]=m.g[8]+8;m.push(site+5);bool known=false;return lowered(m,0x141000790ull,known);
    }
    if(target==0x1405ee490ull){
        // registration (message, wrapper): the scene takes the object out of the wrapper
        U64 n=m.read(0x3002b0000ull,8);m.write(0x3002b0008ull+8*n,m.read(m.g[2],8),8);m.write(0x3002b0000ull,n+1,8);
        m.write(m.g[2]+0x10,1,1);m.g[0]=0;return !m.failed;
    }
    if(target==0x140fba740ull){m.g[0]=0;m.x[0]=Vector{};m.x[0].f(0,-1e10f);return true;}   // no water
    if(target==0x1405eeaf0ull || target==0x1405ee9f0ull){                                // the scene drops the decoy
        for(U64 j=0;j<32;++j)if(m.read(0x3002b0008ull+8*j,8)==m.g[1]){m.write(0x3002b0200ull+j,0,1);break;}
        m.g[0]=0;m.x[0]=Vector{};return !m.failed;
    }
    if(target==0x3000f0118ull){U64 size=(m.g[2]+15)&~15ull;m.g[0]=heap_base+heap_used;heap_used+=size;return true;}
    if(target==0x146c78a90ull){m.g[0]=m.g[1];return fill_bytes(m,m.g[1],m.g[2],m.g[8]);}
    if(target==0x146c783f0ull){m.g[0]=m.g[1];return move_bytes(m,m.g[1],m.g[2],m.g[8]);}
    m.g[0]=0;m.x[0]=Vector{};return true;
}
} }
using namespace wt_sensor::gun_lift;
static bool read_exact(FILE* f,void* p,size_t n){return std::fread(p,1,n,f)==n;}
// START FINAL CALLS [TICKS TIME STEP]: with the last three, the projectile pass for that many
// ticks, with the per-tick inputs tools/gun_explore.py --fly writes.
int main(int argc,char** argv){
    if(argc!=4 && argc!=7)return 2;FILE* f=std::fopen(argv[1],"rb");if(!f)return 2;
    U64 start[6];unsigned count;if(!read_exact(f,start,48) || !read_exact(f,&count,4))return 3;
    std::vector<Region> regions(count);std::vector<std::vector<U8>> data(count);
    for(unsigned j=0;j<count;++j){U64 base,size;unsigned writable;if(!read_exact(f,&base,8) || !read_exact(f,&size,8) || !read_exact(f,&writable,4))return 3;
        data[j].resize(size);if(!read_exact(f,data[j].data(),size))return 3;regions[j]=Region{base,data[j].data(),size,writable!=0};}
    std::fclose(f);
    Machine m;for(auto& r:regions)if(start[5]>=r.base && start[5]<r.base+r.size){m.near_data=r.data;m.near_base=r.base;m.near_size=r.size-16;}
    m.regions=regions.data();m.region_count=count;m.instruction_limit=300000000;
    bool known=false,ok=true;unsigned ticks=argc==7?unsigned(std::atoi(argv[4])):1;
    for(unsigned k=1;k<=ticks && ok;++k){
        if(argc==7){
            double when=std::atof(argv[5])+double(k)*std::atof(argv[6]);float narrow=float(when);U64 bits;unsigned low;
            __builtin_memcpy(&bits,&when,8);__builtin_memcpy(&low,&narrow,4);
            m.write(0x3000402e0ull,bits,8);m.write(0x3002b0390ull,low,4);m.write(0x147b99888ull,0,8);
            for(unsigned r=0;r<16;++r){m.g[r]=0;m.x[r]=Vector{};}
        }
        m.g[1]=start[1];m.g[2]=start[2];m.g[8]=start[3];m.g[9]=start[4];m.g[4]=start[5];
        ok=lowered(m,start[0],known);if(!known)return 4;
    }
    f=std::fopen(argv[2],"wb");if(!f)return 2;std::fwrite(&count,4,1,f);
    for(unsigned j=0;j<count;++j){unsigned writable=1;std::fwrite(&regions[j].base,8,1,f);std::fwrite(&regions[j].size,8,1,f);std::fwrite(&writable,4,1,f);std::fwrite(data[j].data(),1,data[j].size(),f);}
    std::fclose(f);
    f=std::fopen(argv[3],"w");if(!f)return 2;for(auto& c:calls)std::fprintf(f,"%llx %llx\n",c.first,c.second);std::fclose(f);
    std::printf("lowered run: %s, %llu instructions, %zu service calls, rax %llx, stop before %llx\n",ok?"returned":"stopped",m.instructions,calls.size(),m.g[0],stop_address);
    return ok?0:1;
}
