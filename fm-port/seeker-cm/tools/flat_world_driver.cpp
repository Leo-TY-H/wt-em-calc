#include "../flat_world_terrain.h"
alignas(16) static unsigned char input[112],output[40];
static wt_sensor::FlatTerrainScratch scratch;
static unsigned word(unsigned at){unsigned value;__builtin_memcpy(&value,input+at,4);return value;}
static float scalar(unsigned at){float value;__builtin_memcpy(&value,input+at,4);return value;}
extern "C" unsigned char* test_input(){return input;}
extern "C" unsigned char* test_output(){return output;}
extern "C" void test_evaluate(){using namespace wt_sensor;static_assert(sizeof(FlatTerrainGeometry)==44,"Explicit flat geometry wire");FlatTerrainGeometry geometry;__builtin_memcpy(&geometry,input,44);FlatTerrainContext context;float distance=scalar(80),height=scalar(92),normal[3],origin[3],direction[3];__builtin_memcpy(normal,input+96,12);__builtin_memcpy(origin,input+56,12);__builtin_memcpy(direction,input+68,12);bool result=false;
    bool ready=flat_terrain_configure(context,geometry,scratch,word(108));bool ok=ready && (word(44)?flat_terrain_height(&context,scalar(84),scalar(88),height,word(48)?normal:nullptr,result):flat_terrain_ray(&context,origin,direction,distance,word(48)?normal:nullptr,word(52)!=0,result));
    unsigned status=ok?0:2,hit=result;__builtin_memset(output,0,40);__builtin_memcpy(output,&status,4);__builtin_memcpy(output+4,&hit,4);__builtin_memcpy(output+8,&distance,4);__builtin_memcpy(output+12,&height,4);__builtin_memcpy(output+16,normal,12);__builtin_memcpy(output+32,&context.last_instructions,8);
}
#ifndef __wasm__
#include <cstdio>
int main(int argc,char** argv){if(argc!=3)return 2;FILE* f=std::fopen(argv[1],"rb"),*e=std::fopen(argv[2],"rb");if(!f||!e)return 3;unsigned count=0,failed=0;unsigned char expected[40];while(std::fread(input,1,sizeof(input),f)==sizeof(input)){if(std::fread(expected,1,sizeof(expected),e)!=sizeof(expected))return 4;test_evaluate();if(__builtin_memcmp(expected,output,sizeof(output))){if(failed<8){std::printf("mismatch %u:",count);for(unsigned j=0;j<40;++j)if(output[j]!=expected[j])std::printf(" %u:%02x/%02x",j,output[j],expected[j]);std::puts("");}++failed;}++count;}std::printf("cases=%u mismatches=%u\n",count,failed);std::fclose(f);std::fclose(e);return failed?1:0;}
#endif
