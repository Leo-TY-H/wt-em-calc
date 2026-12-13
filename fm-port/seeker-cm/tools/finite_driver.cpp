#include "../finite_response.h"
alignas(8) static unsigned char input[260],output[68];
extern "C" unsigned char* test_input(){return input;}
extern "C" unsigned char* test_output(){return output;}
extern "C" unsigned test_evaluate(){
    __builtin_memcpy(output+4,input+192,64);unsigned mode;__builtin_memcpy(&mode,input+256,4);
    unsigned accepted=wt_sensor::finite_response(input,output+4,mode!=0);__builtin_memcpy(output,&accepted,4);return accepted;
}
#ifndef __wasm__
#include <cstdio>
#include <cstring>
int main(int argc,char** argv){
    if(argc!=3)return 2;FILE* f=std::fopen(argv[1],"rb");FILE* e=std::fopen(argv[2],"rb");if(!f||!e)return 2;
    unsigned cases=0,fail=0;unsigned char expected[68];
    while(std::fread(input,1,sizeof(input),f)==sizeof(input)){
        if(std::fread(expected,1,sizeof(expected),e)!=sizeof(expected))return 2;test_evaluate();
        if(std::memcmp(output,expected,sizeof(output))){if(fail<8){unsigned j=0;while(output[j]==expected[j])++j;std::fprintf(stderr,"case %u byte %u got %02x expected %02x\n",cases,j,output[j],expected[j]);}++fail;}++cases;
    }
    std::printf("{\"cases\":%u,\"mismatches\":%u}\n",cases,fail);return fail?1:0;
}
#endif
