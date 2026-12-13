#include "../radar_support_emitter.h"
alignas(16) static unsigned char input[1168],output[68];
static unsigned word(unsigned at){unsigned v;__builtin_memcpy(&v,input+at,4);return v;}
extern "C" unsigned char* test_input(){return input;}
extern "C" unsigned char* test_output(){return output;}
extern "C" void test_evaluate(){using namespace wt_sensor;RadarTrackingState state;float incoming[3],scalar=0.f;Record record{};
    __builtin_memcpy(&state,input+1032,88);__builtin_memcpy(incoming,input+1120,12);
    bool ok=radar_emitted_response(input,1032,state,incoming,word(1140),word(1144),word(1148),word(1152),input[1156],word(1160)!=0,scalar);
    ok=ok && radar_guidance_signature(input,1032,state,word(1132),word(1136),incoming,word(1140),word(1144),word(1148),word(1152),input[1156],word(1160)!=0,record);
    __builtin_memcpy(output,&scalar,4);__builtin_memcpy(output+4,&record,60);unsigned status=ok?0:2;__builtin_memcpy(output+64,&status,4);
}
#ifndef __wasm__
#include <cstdio>
int main(int argc,char** argv){if(argc!=3)return 2;FILE* f=std::fopen(argv[1],"rb"),*e=std::fopen(argv[2],"rb");if(!f||!e)return 3;unsigned count=0,failed=0;unsigned char expected[68];while(std::fread(input,1,sizeof(input),f)==sizeof(input)){if(std::fread(expected,1,sizeof(expected),e)!=sizeof(expected))return 4;test_evaluate();if(__builtin_memcmp(expected,output,sizeof(output))){if(failed<8){std::printf("mismatch %u:",count);for(unsigned j=0;j<68;++j)if(output[j]!=expected[j])std::printf(" %u:%02x/%02x",j,output[j],expected[j]);std::puts("");}++failed;}++count;}std::printf("cases=%u mismatches=%u\n",count,failed);std::fclose(f);std::fclose(e);return failed?1:0;}
#endif
