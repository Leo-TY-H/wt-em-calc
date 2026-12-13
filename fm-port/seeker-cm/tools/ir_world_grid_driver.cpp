#include "../ir_world_grid.h"
using namespace wt_sensor;
alignas(16) static unsigned char input[672],output[72];
static unsigned word(unsigned o){return image_word(input,o);}static float scalar(unsigned o){return image_float(input,o);}
static IrWorldUnit units[12];static IrWorldProjectile projectiles[12];static IrWorldSource sources[12];
static CmSpatialCell cells[3][1024];static CmSpatialNode nodes[3][13];static CmSpatialGrid grids[3];
static unsigned lookup_unit(void*,unsigned,const IrWorldUnit*& out){out=nullptr;return 0;}
static unsigned category(void*,const IrWorldUnit&,unsigned char& out){out=1;return 0;}
static unsigned actor(void*,unsigned long long key,IrWorldSource& out){if(!key || key>12)return 2;out=sources[key-1];return 0;}
static unsigned owner(void*,const IrWorldProjectile&,const IrWorldUnit*& out){out=nullptr;return 0;}
static unsigned properties(void*,const IrWorldProjectile&,IrWorldProjectileProperties& out){out={true,300.f,5.f};return 0;}
static unsigned special(void*,const IrWorldProjectile&,bool& out){out=false;return 0;}
static unsigned distance(void*,const IrWorldProjectile&,float& out){out=1.f;return 0;}
extern "C" unsigned char* test_input(){return input;}extern "C" unsigned char* test_output(){return output;}
extern "C" void test_evaluate(){
    __builtin_memset(output,0,sizeof(output));__builtin_memset(cells,0,sizeof(cells));__builtin_memset(nodes,0,sizeof(nodes));
    unsigned count=word(92);if(count>12 || word(64)>4){image_word_set(output,0,2);return;}
    for(unsigned g=0;g<3;++g){unsigned dimension=g==2?16:32;grids[g]={11,dimension-1,dimension,float(dimension-1)*2048.f,0.f,cells[g],nodes[g],13,13};}
    for(unsigned i=0;i<count;++i){unsigned at=96+i*48,g=word(at+20);if(g>2){image_word_set(output,0,2);return;}
        auto& node=nodes[g][i+1];__builtin_memcpy(node.xyz,input+at,16);node.actor_key=i+1;
        auto& grid=grids[g];grid.max_radius=smax(grid.max_radius,node.radius);
        unsigned cell=(cm_grid_coarse(node.xyz[2],11)&grid.mask)*grid.dimension+(cm_grid_coarse(node.xyz[0],11)&grid.mask);
        auto& chain=cells[g][cell];node.prev_delta=cm_grid_delta(unsigned(chain.tail),i+1);node.next_delta=cm_grid_delta(0,i+1);
        if(chain.tail)nodes[g][chain.tail].next_delta=cm_grid_delta(i+1,unsigned(chain.tail));else chain.head=int(i+1);chain.tail=int(i+1);
        unsigned identity=word(at+16);units[i]={i+1,identity,identity,word(at+32),word(at+36),word(at+28),static_cast<unsigned short>(word(at+24)),static_cast<unsigned short>(word(at+40)),static_cast<unsigned char>(word(at+44)),0,false,false,node.radius*node.radius};
        projectiles[i]={i+1,identity,identity,word(at+24),1,1,0.f,node.radius*2.f,node.radius*2.f,node.radius,0.f};
        sources[i]={identity,g==2?nullptr:&units[i],g==2?&projectiles[i]:nullptr,nullptr};
    }
    IrSceneQuery q{};__builtin_memcpy(q.origin,input,40);q.family=word(40);q.context_identity=word(44);q.selection_flags=word(48);
    q.option4=input[52];q.option5=input[53];q.option6=input[54];q.option12=input[55];q.option13=input[56];q.target_radius_min=scalar(60);
    IrWorldSource entries[16]{};for(unsigned i=0;i<word(64);++i)entries[i].source_key=word(68+4*i);
    IrWorldVector result{entries,word(64),16};IrWorldGridServices services{};
    services.sources.unit=lookup_unit;services.sources.category=category;services.sources.owner=owner;services.sources.properties=properties;services.sources.special=special;services.sources.distance=distance;
    services.sources.global_flags=word(84);services.sources.visibility_setting=scalar(88);services.air=&grids[0];services.ground=&grids[1];services.projectiles=&grids[2];services.actor=actor;
    unsigned status=ir_world_enumerate(q,result,services);image_word_set(output,0,status);image_word_set(output,4,result.count);
    for(unsigned i=0;i<result.count && i<16;++i)image_word_set(output,8+i*4,unsigned(result.data[i].source_key));
}
#if !defined(__wasm__)
#include <cstdio>
#include <cstring>
int main(int argc,char** argv){if(argc!=3)return 2;auto a=std::fopen(argv[1],"rb"),b=std::fopen(argv[2],"rb");if(!a||!b)return 2;
    unsigned count=0,failures=0;unsigned char expected[72];size_t got;
    while((got=std::fread(input,1,sizeof(input),a))!=0){if(got!=sizeof(input)||std::fread(expected,1,sizeof(expected),b)!=sizeof(expected))return 3;
        test_evaluate();if(std::memcmp(output,expected,sizeof(output))){if(failures<8){std::printf("mismatch %u",count);for(unsigned j=0;j<72;++j)if(output[j]!=expected[j])std::printf(" %u:%02x/%02x",j,output[j],expected[j]);std::puts("");}++failures;}++count;}
    if(std::ferror(a)||std::fgetc(b)!=EOF||std::ferror(b))return 3;std::printf("cases=%u failures=%u\n",count,failures);return failures?1:0;}
#endif
