#include "../seeker_random.h"
using namespace wt_sensor;
alignas(8) static unsigned char input[348],output[144],trace[32];static u32 calls;
static u32 word(unsigned at){u32 v;__builtin_memcpy(&v,input+at,4);return v;}
static float scalar(unsigned at){float v;__builtin_memcpy(&v,input+at,4);return v;}
extern "C" unsigned char* test_input(){return input;}
extern "C" unsigned char* test_output(){return output;}
static bool ray(void*,const float* origin,const float* direction,float initial,float scale,float& distance,u32& id){
    ++calls;__builtin_memcpy(trace,origin,12);__builtin_memcpy(trace+12,direction,12);__builtin_memcpy(trace+24,&initial,4);__builtin_memcpy(trace+28,&scale,4);distance=scalar(340);id=17;return word(336)!=0;
}
extern "C" unsigned test_evaluate(){
    unsigned char state[104];float body[11];__builtin_memcpy(state,input+184,104);__builtin_memcpy(body,input+288,44);u32 seed=word(332);PointRayService services{nullptr,ray,scalar(344)};calls=0;__builtin_memset(trace,0xa5,32);
    unsigned status=optical_point_jitter(input,state,body,seed,services);__builtin_memcpy(output,state,104);__builtin_memcpy(output+104,&seed,4);__builtin_memcpy(output+108,&calls,4);__builtin_memcpy(output+112,trace,32);return status;
}
#ifndef __wasm__
#include <cstdio>
#include <cstring>
int main(int argc,char** argv){
    if(argc!=3)return 2;FILE* f=std::fopen(argv[1],"rb");FILE* e=std::fopen(argv[2],"rb");if(!f||!e)return 2;
    unsigned cases=0,fail=0;unsigned char expected[144];
    while(std::fread(input,1,sizeof(input),f)==sizeof(input)){
        if(std::fread(expected,1,sizeof(expected),e)!=sizeof(expected))return 2;if(test_evaluate())return 3;
        if(std::memcmp(output,expected,sizeof(output))){if(fail<8){unsigned j=0;while(output[j]==expected[j])++j;std::fprintf(stderr,"case %u byte %u got %02x expected %02x\n",cases,j,output[j],expected[j]);}++fail;}++cases;
    }
    std::printf("{\"cases\":%u,\"mismatches\":%u}\n",cases,fail);return fail?1:0;
}
#endif
