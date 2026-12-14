#include "../radar_observation_sampled.h"
alignas(16) static unsigned char input[1656],output[56];
static wt_sensor::RadarGroundScratch scratch;
static unsigned word(unsigned at){unsigned v;__builtin_memcpy(&v,input+at,4);return v;}
extern "C" unsigned char* test_input(){return input;}
extern "C" unsigned char* test_output(){return output;}
extern "C" void test_evaluate(){using namespace wt_sensor;using namespace radar_lift;RadarGateProperties gates;__builtin_memcpy(&gates,input+336,108);unsigned char globals[352];__builtin_memcpy(globals,input+764,352);unsigned one=1,zero=0;__builtin_memcpy(globals+0x158,&one,4);__builtin_memcpy(globals+0x154,&one,4);__builtin_memcpy(globals+0x150,&one,4);
    Region regions[7]={{0x14808d900,globals,352,true},{0x148039ea0,reinterpret_cast<unsigned char*>(&zero),4,false}};
    for(unsigned j=0;j<5;++j)regions[2+j]={0x400000ull+j*0x1000ull,input+1116+j*96,96,false};
    RadarReturn result;__builtin_memcpy(&result,input+1596,52);unsigned long long instructions=0;auto status=radar_sampled_ground(input,gates,input+444,regions,7,word(1648)!=0,scratch,20000000,instructions,result);
    unsigned code=unsigned(status);__builtin_memcpy(output,&code,4);__builtin_memcpy(output+4,&result,52);
}
#ifndef __wasm__
#include <cstdio>
int main(int argc,char** argv){if(argc!=3)return 2;FILE* f=std::fopen(argv[1],"rb"),*e=std::fopen(argv[2],"rb");if(!f||!e)return 3;unsigned count=0,failed=0;unsigned char expected[56];while(std::fread(input,1,sizeof(input),f)==sizeof(input)){if(std::fread(expected,1,sizeof(expected),e)!=sizeof(expected))return 4;test_evaluate();if(__builtin_memcmp(expected,output,sizeof(output))){if(failed<8){std::printf("mismatch %u:",count);for(unsigned j=0;j<56;++j)if(output[j]!=expected[j])std::printf(" %u:%02x/%02x",j,output[j],expected[j]);std::puts("");}++failed;}++count;}std::printf("cases=%u mismatches=%u\n",count,failed);std::fclose(f);std::fclose(e);return failed?1:0;}
#endif
