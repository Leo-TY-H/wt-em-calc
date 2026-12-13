#include "../optical_frame.h"
alignas(8) static unsigned char input[36],output[48];
extern "C" unsigned char* test_input(){return input;}
extern "C" unsigned char* test_output(){return output;}
extern "C" unsigned test_evaluate(){float f[9],out[12];__builtin_memcpy(f,input,36);wt_sensor::optical_frame(f,f+4,f+6,out);__builtin_memcpy(output,out,48);return 0;}
#ifndef __wasm__
#include <cstdio>
#include <cstring>
int main(int argc,char** argv){
    if(argc!=3)return 2;FILE* f=std::fopen(argv[1],"rb");FILE* e=std::fopen(argv[2],"rb");if(!f||!e)return 2;
    unsigned cases=0,fail=0;unsigned char expected[48];
    while(std::fread(input,1,sizeof(input),f)==sizeof(input)){
        if(std::fread(expected,1,sizeof(expected),e)!=sizeof(expected))return 2;test_evaluate();
        if(std::memcmp(output,expected,sizeof(output))){if(fail<8){unsigned j=0;while(output[j]==expected[j])++j;std::fprintf(stderr,"case %u byte %u got %02x expected %02x\n",cases,j,output[j],expected[j]);}++fail;}++cases;
    }
    std::printf("{\"cases\":%u,\"mismatches\":%u}\n",cases,fail);return fail?1:0;
}
#endif
