#include "../engine_observation.h"
alignas(8) static unsigned char input[352],output[88];
static unsigned word(unsigned n){unsigned v;__builtin_memcpy(&v,input+n,4);return v;}
struct Services{unsigned code=0;void lock(){code=(code<<4)|1;}void unlock(){code=(code<<4)|2;}};
extern "C" unsigned char* test_input(){return input;}
extern "C" unsigned char* test_output(){return output;}
extern "C" void test_evaluate(){
    wt_sensor::EngineObservation current,result;short net[16];unsigned char cache[4][16];
    __builtin_memcpy(&current,input,80);__builtin_memcpy(net,input+80,32);__builtin_memcpy(cache,input+156,64);__builtin_memcpy(&result,input+220,80);
    wt_sensor::EngineObservedUnit nodes[4];const wt_sensor::EngineObservedUnit* units[4];
    for(unsigned j=0;j<4;++j){nodes[j]={100ull+j,cache,word(152),input[134]!=0};units[j]=&nodes[j];}
    wt_sensor::EngineObservationWorld world{input[128]!=0,input[129],input[130],input[131],input[132]!=0,input[133],units,word(148),word(140),100ull+word(144)};
    Services services;unsigned status=wt_sensor::observe_engines(current,net,input+112,word(136),world,result,services)?0:1;
    __builtin_memcpy(output,&result,80);__builtin_memcpy(output+80,&services.code,4);__builtin_memcpy(output+84,&status,4);
}
#if !defined(__wasm__)
#include <cstdio>
#include <cstring>
int main(int argc,char** argv){
    if(argc!=3)return 2;auto a=std::fopen(argv[1],"rb"),b=std::fopen(argv[2],"rb");if(!a||!b)return 2;
    unsigned n=0,failed=0;unsigned char expected[88];size_t got;
    while((got=std::fread(input,1,352,a))!=0){
        if(got!=352||std::fread(expected,1,88,b)!=88)return 3;test_evaluate();
        if(std::memcmp(expected,output,88)){if(failed<8)std::printf("mismatch %u\n",n);++failed;}++n;
    }
    if(std::ferror(a)||std::fgetc(b)!=EOF||std::ferror(b))return 3;
    std::fclose(a);std::fclose(b);std::printf("cases=%u failures=%u\n",n,failed);return failed?1:0;
}
#endif
