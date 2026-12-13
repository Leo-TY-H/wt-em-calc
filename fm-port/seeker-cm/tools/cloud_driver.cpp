#include "../cloud_radius.h"
using namespace wt_sensor;
alignas(8) static unsigned char input[60],output[4];
extern "C" unsigned char* test_input(){return input;}
extern "C" unsigned char* test_output(){return output;}
extern "C" unsigned test_evaluate(){
    float state[6];CloudRadiusSettings settings;u32 options[2];__builtin_memcpy(state,input,24);__builtin_memcpy(&settings,input+24,28);__builtin_memcpy(options,input+52,8);
    float radius=cloud_radius_step(static_cast<unsigned char>(options[0]),state[0],state[1],state+2,state[5],settings,options[1]!=0);__builtin_memcpy(output,&radius,4);return 0;
}
#ifndef __wasm__
#include <cstdio>
#include <cstring>
int main(int argc,char** argv){
    if(argc!=3)return 2;FILE* f=std::fopen(argv[1],"rb");FILE* e=std::fopen(argv[2],"rb");if(!f||!e)return 2;
    unsigned cases=0,fail=0;unsigned char expected[4];
    while(std::fread(input,1,sizeof(input),f)==sizeof(input)){
        if(std::fread(expected,1,sizeof(expected),e)!=sizeof(expected))return 2;test_evaluate();
        if(std::memcmp(output,expected,4)){if(fail<8)std::fprintf(stderr,"case %u mismatch\n",cases);++fail;}++cases;
    }
    std::printf("{\"cases\":%u,\"mismatches\":%u}\n",cases,fail);return fail?1:0;
}
#endif
