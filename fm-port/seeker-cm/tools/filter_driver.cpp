#include "../seeker_filter.h"
alignas(8) static unsigned char input[112],output[32];
extern "C" unsigned char* test_input(){return input;}
extern "C" unsigned char* test_output(){return output;}
extern "C" unsigned test_evaluate(){
    wt_sensor::SharedProperties p;wt_sensor::SharedState state;float q[4],m[3],dt;unsigned options[3];
    __builtin_memcpy(&p,input,36);__builtin_memcpy(&state,input+36,32);__builtin_memcpy(q,input+68,16);__builtin_memcpy(m,input+84,12);__builtin_memcpy(&dt,input+96,4);__builtin_memcpy(options,input+100,12);
    wt_sensor::shared_update(p,q,m,state,dt,options[0]!=0,options[1]!=0,options[2]!=0);__builtin_memcpy(output,&state,32);return 0;
}
#ifndef __wasm__
#include <cstdio>
#include <cstring>
int main(int argc,char** argv){
    if(argc!=3)return 2;FILE* f=std::fopen(argv[1],"rb");FILE* e=std::fopen(argv[2],"rb");if(!f||!e)return 2;
    unsigned cases=0,fail=0;unsigned char expected[32];
    while(std::fread(input,1,sizeof(input),f)==sizeof(input)){
        if(std::fread(expected,1,sizeof(expected),e)!=sizeof(expected))return 2;test_evaluate();
        if(std::memcmp(output,expected,sizeof(output))){if(fail<8){unsigned j=0;while(output[j]==expected[j])++j;std::fprintf(stderr,"case %u byte %u got %02x expected %02x\n",cases,j,output[j],expected[j]);}++fail;}++cases;
    }
    std::printf("{\"cases\":%u,\"mismatches\":%u}\n",cases,fail);return fail?1:0;
}
#endif
