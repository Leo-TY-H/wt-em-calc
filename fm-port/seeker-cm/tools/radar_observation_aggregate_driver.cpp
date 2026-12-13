#include "../radar_observation_aggregate.h"
#include "../radar_observation_result.h"
#include "../radar_world_search_loop.h"
#include "../radar_observation_world.h"
#include "../radar_observation_source.h"
#include "../radar_world_visibility.h"
#include "../radar_manager_flight.h"
#include "../radar_manager_runtime.h"
alignas(16) static unsigned char input[2304],output[340];
static unsigned word(unsigned at){unsigned v;__builtin_memcpy(&v,input+at,4);return v;}
extern "C" unsigned char* test_input(){return input;}
extern "C" unsigned char* test_output(){return output;}
struct Services {
    wt_sensor::RadarReturnStatus target_return(unsigned index,wt_sensor::RadarReturnVisibility& seen,wt_sensor::RadarReturn& out,wt_sensor::RadarAggregateTarget& target){
        unsigned at=448+index*76;target.side=word(at+4);__builtin_memcpy(&target.source,input+at+8,8);__builtin_memcpy(&seen,input+at+16,8);__builtin_memcpy(&out,input+at+24,52);return wt_sensor::RadarReturnStatus(word(at));
    }
    bool clutter(float,float,float,wt_sensor::RadarAggregateClutter& value){__builtin_memcpy(&value,input+412,32);return true;}
};
extern "C" void test_evaluate(){
    using namespace wt_sensor;static_assert(sizeof(RadarAggregateClutter)==32,"Clutter wire");RadarAggregateSettings p;RadarAggregate out;RadarReturnVisibility seen;float receiver[12];RadarAggregateSample samples[24];Services services;
    __builtin_memcpy(&p,input,20);__builtin_memcpy(receiver,input+20,48);__builtin_memcpy(&seen,input+68,8);__builtin_memcpy(&out,input+76,328);
    RadarReturnStatus status=word(404)>24?RadarReturnStatus::dependency:word(408)?radar_aggregate_strongest(word(404),p,seen,out,services):radar_aggregate_returns(word(404),receiver,p,samples,24,seen,out,services);
    __builtin_memcpy(output,&out,328);__builtin_memcpy(output+328,&seen,8);unsigned code=unsigned(status);__builtin_memcpy(output+336,&code,4);
}
#ifndef __wasm__
#include <cstdio>
int main(int argc,char** argv){if(argc!=3)return 2;FILE* f=std::fopen(argv[1],"rb"),*e=std::fopen(argv[2],"rb");if(!f||!e)return 3;unsigned count=0,failed=0;unsigned char expected[340];while(std::fread(input,1,sizeof(input),f)==sizeof(input)){if(std::fread(expected,1,sizeof(expected),e)!=sizeof(expected))return 4;test_evaluate();if(__builtin_memcmp(expected,output,sizeof(output))){if(failed<8){std::printf("mismatch %u:",count);for(unsigned j=0;j<340;++j)if(output[j]!=expected[j])std::printf(" %u:%02x/%02x",j,output[j],expected[j]);std::puts("");}++failed;}++count;}std::printf("cases=%u mismatches=%u\n",count,failed);std::fclose(f);std::fclose(e);return failed?1:0;}
#endif
