#include "../thermal.h"
// Fixed 16-row transport is a test fixture only. Production takes pointer/count.
alignas(8) static unsigned char input[1156];
static wt_sensor::Record output;
extern "C" unsigned char* thermal_input(){return input;}
extern "C" unsigned char* thermal_output(){return output.bytes;}
extern "C" unsigned thermal_evaluate(){
    unsigned count;__builtin_memcpy(&count,input+960,4);
    bool avx=(count&0x80000000u)!=0;count&=0x7fffffffu;
    if(count>16)return wt_sensor::invalid;
    auto fn=avx?wt_sensor::signature_thermal_avx:wt_sensor::signature_thermal_sse;
    return fn(input,*reinterpret_cast<wt_sensor::Query*>(input+840),
        *reinterpret_cast<wt_sensor::ThermalSettings*>(input+940),
        reinterpret_cast<wt_sensor::ThermalRow*>(input+964),count,output);
}
#ifndef __wasm__
#include <cstdio>
#include <cstring>
int main(int argc,char** argv){
    if(argc!=3)return 2;
    FILE* f=std::fopen(argv[1],"rb");FILE* e=std::fopen(argv[2],"rb");if(!f||!e)return 2;
    unsigned count=0,fail=0;unsigned char expected[64];
    while(std::fread(input,1,sizeof(input),f)==sizeof(input)){
        if(std::fread(expected,1,64,e)!=64)return 2;
        __builtin_memset(output.bytes,0xa5,60);
        unsigned status=thermal_evaluate(),wanted;__builtin_memcpy(&wanted,expected,4);
        if(status!=wanted||std::memcmp(output.bytes,expected+4,60)){if(fail<8)std::fprintf(stderr,"case %u status %u\n",count,status);++fail;}
        ++count;
    }
    std::printf("{\"cases\":%u,\"mismatches\":%u}\n",count,fail);return fail?1:0;
}
#endif
