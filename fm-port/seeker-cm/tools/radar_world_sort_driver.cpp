#include "../radar_world_sort.h"
alignas(16) static unsigned char input[3088],output[3072];
extern "C" unsigned char* test_input(){return input;}
extern "C" unsigned char* test_output(){return output;}
extern "C" void test_evaluate(){using namespace wt_sensor;RadarSearchTrial rows[256];unsigned count,budget;__builtin_memcpy(&count,input,4);__builtin_memcpy(&budget,input+4,4);__builtin_memcpy(rows,input+16,3072);
    if(count<=256){if(budget==0xffffffffu)radar_search_sort(rows,count);else if(count)RadarTrialSort{rows}.loop(0,count,budget);}__builtin_memcpy(output,rows,3072);
}
#ifndef __wasm__
#include <cstdio>
int main(int argc,char** argv){if(argc!=3)return 2;FILE* f=std::fopen(argv[1],"rb"),*e=std::fopen(argv[2],"rb");if(!f||!e)return 3;unsigned count=0,failed=0;unsigned char expected[3072];while(std::fread(input,1,sizeof(input),f)==sizeof(input)){if(std::fread(expected,1,sizeof(expected),e)!=sizeof(expected))return 4;test_evaluate();if(__builtin_memcmp(expected,output,sizeof(output))){if(failed<8)std::printf("mismatch %u\n",count);++failed;}++count;}std::printf("cases=%u mismatches=%u\n",count,failed);std::fclose(f);std::fclose(e);return failed?1:0;}
#endif
