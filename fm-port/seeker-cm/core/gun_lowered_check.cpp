// Runs the lowered per-gun update on a memory dump written by tools/gun_explore.py --dump
// and writes the final memory and the service calls, for comparison with the emulated
// original (tools/gun_lowered_compare.py). Services answer as the exploration does:
// result 0, except the allocator, which is the same bump allocation.
#include "../release_math.h"
#include "../cm_attachment_math.h"
#include "../ir_world_shell_pose.h"
#include "gun_lowered.cpp"
#include <cstdio>
#include <cstdlib>
#include <vector>
namespace wt_sensor { namespace gun_lift {
static std::vector<std::pair<U64,U64>> calls;static U64 heap_base=0x300070000ull,heap_used=0;
bool service(Machine& m,U64 target,U64 site){
    calls.push_back({site,target});
    if(target==0x146c07c2cull){U64 size=(m.g[1]+15)&~15ull;m.g[0]=heap_base+heap_used;heap_used+=size;return true;}
    if(target==0x146c6fc60ull || target==0x146c70360ull || target==0x146c714f4ull || target==0x146c70c90ull){
        float v=m.x[0].f(0),r=0.f;bool ok=true;   // the checked ports of the game's sinf, cosf, acosf, asinf
        if(target==0x146c6fc60ull)ok=wt_sensor::release_sine(v,false,r);
        else if(target==0x146c70360ull)ok=wt_sensor::cm_attachment_cosine(v,false,r);
        else if(target==0x146c714f4ull)ok=wt_sensor::ir_shell_acos(v,r);
        else r=wt_sensor::response_asin(v);
        if(!ok){m.failed=true;return false;}
        m.x[0]=Vector{};m.x[0].f(0,r);m.g[0]=0;return true;
    }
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
    if(target==0x3000f0118ull){U64 size=(m.g[2]+15)&~15ull;m.g[0]=heap_base+heap_used;heap_used+=size;return true;}
    if(target==0x146c78a90ull){m.g[0]=m.g[1];return fill_bytes(m,m.g[1],m.g[2],m.g[8]);}
    if(target==0x146c783f0ull){m.g[0]=m.g[1];return move_bytes(m,m.g[1],m.g[2],m.g[8]);}
    m.g[0]=0;m.x[0]=Vector{};return true;
}
} }
using namespace wt_sensor::gun_lift;
static bool read_exact(FILE* f,void* p,size_t n){return std::fread(p,1,n,f)==n;}
int main(int argc,char** argv){
    if(argc!=4)return 2;FILE* f=std::fopen(argv[1],"rb");if(!f)return 2;
    U64 start[6];unsigned count;if(!read_exact(f,start,48) || !read_exact(f,&count,4))return 3;
    std::vector<Region> regions(count);std::vector<std::vector<U8>> data(count);
    for(unsigned j=0;j<count;++j){U64 base,size;unsigned writable;if(!read_exact(f,&base,8) || !read_exact(f,&size,8) || !read_exact(f,&writable,4))return 3;
        data[j].resize(size);if(!read_exact(f,data[j].data(),size))return 3;regions[j]=Region{base,data[j].data(),size,writable!=0};}
    std::fclose(f);
    Machine m;m.regions=regions.data();m.region_count=count;m.instruction_limit=3000000;
    m.g[1]=start[1];m.g[2]=start[2];m.g[8]=start[3];m.g[9]=start[4];m.g[4]=start[5];
    bool known=false,ok=lowered(m,start[0],known);if(!known)return 4;
    f=std::fopen(argv[2],"wb");if(!f)return 2;std::fwrite(&count,4,1,f);
    for(unsigned j=0;j<count;++j){unsigned writable=1;std::fwrite(&regions[j].base,8,1,f);std::fwrite(&regions[j].size,8,1,f);std::fwrite(&writable,4,1,f);std::fwrite(data[j].data(),1,data[j].size(),f);}
    std::fclose(f);
    f=std::fopen(argv[3],"w");if(!f)return 2;for(auto& c:calls)std::fprintf(f,"%llx %llx\n",c.first,c.second);std::fclose(f);
    std::printf("lowered run: %s, %llu instructions, %zu service calls, rax %llx, stop before %llx\n",ok?"returned":"stopped",m.instructions,calls.size(),m.g[0],stop_address);
    return ok?0:1;
}
