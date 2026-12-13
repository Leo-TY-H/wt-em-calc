#include "../seeker_designation.h"
using namespace wt_sensor;
alignas(8) static unsigned char input[112],output[36];
extern "C" unsigned char* test_input(){return input;}
extern "C" unsigned char* test_output(){return output;}
extern "C" unsigned test_evaluate(){
    SharedProperties p;SharedState s;float q[4],direction[3],rate[3];u32 mode,accepted=0;
    __builtin_memcpy(&p,input,36);__builtin_memcpy(&s,input+36,32);__builtin_memcpy(q,input+68,16);
    __builtin_memcpy(direction,input+84,12);__builtin_memcpy(rate,input+96,12);__builtin_memcpy(&mode,input+108,4);
    if(mode==2)shared_reseed(p,q,direction,rate,s);else accepted=shared_designate(p,q,direction,rate,s,mode!=0);
    __builtin_memcpy(output,&s,32);__builtin_memcpy(output+32,&accepted,4);return 0;
}
#ifndef __wasm__
#include <cstdio>
#include <cstring>
int main(int argc,char** argv){
    if(argc!=3)return 2;FILE* f=std::fopen(argv[1],"rb");FILE* e=std::fopen(argv[2],"rb");if(!f||!e)return 2;
    unsigned cases=0,fail=0;unsigned char expected[36];
    while(std::fread(input,1,sizeof(input),f)==sizeof(input)){
        if(std::fread(expected,1,sizeof(expected),e)!=sizeof(expected))return 2;test_evaluate();
        if(std::memcmp(output,expected,sizeof(output))){if(fail<8){unsigned j=0;while(output[j]==expected[j])++j;std::fprintf(stderr,"case %u byte %u got %02x expected %02x\n",cases,j,output[j],expected[j]);}++fail;}++cases;
    }
    std::printf("{\"cases\":%u,\"mismatches\":%u}\n",cases,fail);return fail?1:0;
}
#endif
