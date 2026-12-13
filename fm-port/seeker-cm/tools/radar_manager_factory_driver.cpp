#include "../radar_manager_factory.h"
alignas(16) static unsigned char input[2816],output[876];
static unsigned word(unsigned at){unsigned v;__builtin_memcpy(&v,input+at,4);return v;}
extern "C" unsigned char* test_input(){return input;}
extern "C" unsigned char* test_output(){return output;}
static unsigned assign(void*,unsigned char tag,bool flag){output[868]=1;output[869]=tag;output[870]=flag;return 0;}
extern "C" void test_evaluate(){using namespace wt_sensor;RadarPrelaunchImage pre;RadarFlightImage state;__builtin_memset(output,0,sizeof(output));
 __builtin_memcpy(pre.bytes,input+1808,256);__builtin_memcpy(state.bytes,input+2064,608);
 bool ok=radar_prelaunch_factory(input,1808,0x10000000,pre);unsigned flags=word(2692),seed=word(2688);
 if(flags&1){__builtin_memcpy(pre.bytes+0x68,input+2696,76);__builtin_memcpy(pre.bytes+0xd0,input+2772,44);pre.bytes[0x5c]=input[2063];}
 ok=ok&&radar_flight_factory(input,1808,0x10000000,pre,state);__builtin_memcpy(state.bytes+8,input+2672,16);
 if(flags&2){RadarLaunchServices services{nullptr,assign};ok=ok && !radar_manager_launch(input,1808,state,seed,services);}
 __builtin_memcpy(output,pre.bytes,256);__builtin_memcpy(output+256,state.bytes,608);__builtin_memcpy(output+864,&seed,4);unsigned status=ok?0:2;__builtin_memcpy(output+872,&status,4);
}
#ifndef __wasm__
#include <cstdio>
int main(int argc,char** argv){if(argc!=3)return 2;FILE* f=std::fopen(argv[1],"rb"),*e=std::fopen(argv[2],"rb");if(!f||!e)return 3;unsigned count=0,failed=0;unsigned char expected[876];while(std::fread(input,1,sizeof(input),f)==sizeof(input)){if(std::fread(expected,1,sizeof(expected),e)!=sizeof(expected))return 4;test_evaluate();if(__builtin_memcmp(expected,output,sizeof(output))){if(failed<8){std::printf("mismatch %u:",count);for(unsigned j=0;j<876;++j)if(output[j]!=expected[j])std::printf(" %u:%02x/%02x",j,output[j],expected[j]);std::puts("");}++failed;}++count;}std::printf("cases=%u mismatches=%u\n",count,failed);std::fclose(f);std::fclose(e);return failed?1:0;}
#endif
