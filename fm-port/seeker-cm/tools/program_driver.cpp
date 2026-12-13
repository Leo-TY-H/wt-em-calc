#include "../countermeasure_program.h"
using namespace wt_sensor;
alignas(8) static unsigned char input[44],output[1792];
extern "C" unsigned char* test_input(){return input;}
extern "C" unsigned char* test_output(){return output;}
extern "C" unsigned test_evaluate(){
    CountermeasureProgramState s;CountermeasureProgram p;CountermeasureTrigger trigger;float dt;u32 mode;
    __builtin_memcpy(&s,input,12);__builtin_memcpy(&p,input+12,12);__builtin_memcpy(&dt,input+24,4);__builtin_memcpy(&mode,input+28,4);__builtin_memcpy(&trigger,input+32,12);
    for(unsigned tick=0;tick<64;++tick){u32 fired=countermeasure_program_step(s,p,dt);if(fired)countermeasure_trigger(mode,trigger);
        unsigned char* o=output+tick*28;__builtin_memcpy(o,&s,12);__builtin_memcpy(o+12,&fired,4);__builtin_memcpy(o+16,&trigger,12);
    }
    return 0;
}
#ifndef __wasm__
#include <cstdio>
#include <cstring>
int main(int argc,char** argv){
    if(argc!=3)return 2;FILE* f=std::fopen(argv[1],"rb");FILE* e=std::fopen(argv[2],"rb");if(!f||!e)return 2;
    unsigned cases=0,fail=0;unsigned char expected[1792];
    while(std::fread(input,1,sizeof(input),f)==sizeof(input)){
        if(std::fread(expected,1,sizeof(expected),e)!=sizeof(expected))return 2;test_evaluate();
        if(std::memcmp(output,expected,sizeof(output))){if(fail<8){unsigned j=0;while(output[j]==expected[j])++j;std::fprintf(stderr,"case %u tick %u byte %u got %02x expected %02x\n",cases,j/28,j%28,output[j],expected[j]);}++fail;}++cases;
    }
    std::printf("{\"cases\":%u,\"ticks\":%u,\"mismatches\":%u}\n",cases,cases*64,fail);return fail?1:0;
}
#endif
