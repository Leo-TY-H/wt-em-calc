#include "../radar_observation_gates.h"
#ifndef __wasm__
#include <cstdio>
#endif
alignas(16) static unsigned char input[256],output[20];
extern "C" unsigned char* test_input(){return input;}
extern "C" unsigned char* test_output(){return output;}
extern "C" void test_evaluate(){
    using namespace wt_sensor;RadarGateProperties p;RadarGateSignal s;RadarGateResult result;
    static_assert(sizeof(s)==92,"Gate signal wire size");
    __builtin_memcpy(&p,input,108);__builtin_memcpy(&s,input+108,92);__builtin_memcpy(&result,input+224,16);
    unsigned kind,count;__builtin_memcpy(&kind,input+200,4);__builtin_memcpy(&count,input+220,4);RadarGateStatus status;
    if(!kind)status=radar_return_gates(p,s,result);
    else{RadarExcludedInterval holes[2];__builtin_memcpy(holes,input+204,16);RadarChannelResult axis;
        status=count>2?RadarGateStatus::math_dependency:radar_channel_gain(p.distance,s.distance,holes,count,s.use_reference,axis);
        if(status!=RadarGateStatus::math_dependency){result.gain=axis.gain;result.reference_gain=axis.reference_gain;result.distance=axis.value;}
    }
    __builtin_memcpy(output,&result,16);unsigned code=unsigned(status);__builtin_memcpy(output+16,&code,4);
}
#ifndef __wasm__
int main(int argc,char** argv){if(argc!=3)return 2;FILE* f=std::fopen(argv[1],"rb"),*e=std::fopen(argv[2],"rb");if(!f||!e)return 3;unsigned count=0,failed=0;unsigned char expected[20];while(std::fread(input,1,sizeof(input),f)==sizeof(input)){if(std::fread(expected,1,sizeof(expected),e)!=sizeof(expected))return 4;test_evaluate();if(__builtin_memcmp(expected,output,sizeof(output))){if(failed<8)std::printf("mismatch %u\n",count);++failed;}++count;}std::printf("cases=%u mismatches=%u\n",count,failed);std::fclose(f);std::fclose(e);return failed?1:0;}
#endif
