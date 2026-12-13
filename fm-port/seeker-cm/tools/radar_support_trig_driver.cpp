#include "../radar_support_trig.h"
alignas(16) static unsigned char input[16],output[8];
extern "C" unsigned char* test_input(){return input;}
extern "C" unsigned char* test_output(){return output;}
extern "C" void test_evaluate(){unsigned kind,dispatch;float value,result=0.f;__builtin_memcpy(&kind,input,4);__builtin_memcpy(&dispatch,input+4,4);__builtin_memcpy(&value,input+8,4);unsigned status=wt_sensor::radar_scalar_trig(value,kind!=0,dispatch!=0,result)?0:2;__builtin_memcpy(output,&result,4);__builtin_memcpy(output+4,&status,4);}
#ifndef __wasm__
#include <cstdio>
int main(int argc,char** argv){if(argc!=3)return 2;FILE* f=std::fopen(argv[1],"rb"),*e=std::fopen(argv[2],"rb");if(!f||!e)return 3;unsigned count=0,failed=0;unsigned char expected[8];while(std::fread(input,1,sizeof(input),f)==sizeof(input)){if(std::fread(expected,1,sizeof(expected),e)!=sizeof(expected))return 4;test_evaluate();if(__builtin_memcmp(expected,output,sizeof(output))){if(failed<8){std::printf("mismatch %u:",count);for(unsigned j=0;j<8;++j)if(output[j]!=expected[j])std::printf(" %u:%02x/%02x",j,output[j],expected[j]);std::puts("");}++failed;}++count;}std::printf("cases=%u mismatches=%u\n",count,failed);std::fclose(f);std::fclose(e);return failed?1:0;}
#endif
