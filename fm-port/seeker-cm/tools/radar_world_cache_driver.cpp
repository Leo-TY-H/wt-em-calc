#include "../radar_world_cache.h"
alignas(16) static unsigned char input[512],output[408];
static unsigned word(unsigned at){unsigned v;__builtin_memcpy(&v,input+at,4);return v;}
extern "C" unsigned char* test_input(){return input;}
extern "C" unsigned char* test_output(){return output;}
struct Ray {unsigned calls=0;bool trace(wt_sensor::RadarRayResult& result){++calls;result.result=static_cast<unsigned char>(word(68));result.word0=word(72);result.word1=word(76);return true;}};
extern "C" void test_evaluate(){using namespace wt_sensor;RadarRayCacheEntry entries[8];RadarRayCache cache{entries,word(16),8,{}};__builtin_memcpy(&cache.settings,input,16);__builtin_memcpy(entries,input+96,384);float origin[3],direction[3],now;
    __builtin_memcpy(origin,input+44,12);__builtin_memcpy(direction,input+56,12);__builtin_memcpy(&now,input+40,4);RadarRayResult result{static_cast<unsigned char>(word(80)),word(84),word(88)};Ray ray;
    auto status=radar_cached_ray(word(28)?&cache:nullptr,word(20)!=0,word(24)!=0,word(32),word(36),now,origin,direction,result,ray);
    __builtin_memcpy(output,&cache.count,4);__builtin_memcpy(output+4,entries,384);unsigned r=result.result;__builtin_memcpy(output+388,&r,4);__builtin_memcpy(output+392,&result.word0,4);__builtin_memcpy(output+396,&result.word1,4);__builtin_memcpy(output+400,&ray.calls,4);unsigned code=unsigned(status);__builtin_memcpy(output+404,&code,4);
}
#ifndef __wasm__
#include <cstdio>
int main(int argc,char** argv){if(argc!=3)return 2;FILE* f=std::fopen(argv[1],"rb"),*e=std::fopen(argv[2],"rb");if(!f||!e)return 3;unsigned count=0,failed=0;unsigned char expected[408];while(std::fread(input,1,sizeof(input),f)==sizeof(input)){if(std::fread(expected,1,sizeof(expected),e)!=sizeof(expected))return 4;test_evaluate();if(__builtin_memcmp(expected,output,sizeof(output))){if(failed<8){std::printf("mismatch %u:",count);for(unsigned j=0;j<408;++j)if(output[j]!=expected[j])std::printf(" %u:%02x/%02x",j,output[j],expected[j]);std::puts("");}++failed;}++count;}std::printf("cases=%u mismatches=%u\n",count,failed);std::fclose(f);std::fclose(e);return failed?1:0;}
#endif
