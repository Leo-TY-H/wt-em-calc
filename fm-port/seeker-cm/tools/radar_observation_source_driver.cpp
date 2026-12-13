#include "../radar_observation_source.h"
alignas(16) static unsigned char input[1088],output[72];
static unsigned word(unsigned at){unsigned v;__builtin_memcpy(&v,input+at,4);return v;}
static float scalar(unsigned at){float v;__builtin_memcpy(&v,input+at,4);return v;}
struct Source {
    unsigned long long digest=14695981039346656037ull;
    void bytes(const void* p,unsigned count){auto* v=static_cast<const unsigned char*>(p);for(unsigned j=0;j<count;++j){digest^=v[j];digest*=1099511628211ull;}}
    void tag(unsigned value){bytes(&value,4);}
    bool availability(unsigned family,unsigned mask,float scale,float& value){tag(1);bytes(&family,4);bytes(&mask,4);bytes(&scale,4);value=scalar(728);return true;}
    bool part_bounds(int part,wt_sensor::RadarSourceBounds& bounds){tag(2);bytes(&part,4);__builtin_memcpy(&bounds,input+812,24);return true;}
    bool pose(float time,wt_sensor::RadarSourcePose& pose){tag(3);bytes(&time,4);__builtin_memcpy(&pose,input+(time==scalar(704)?732:772),40);return true;}
    bool water_height(const float* position,bool& present,float& height){tag(4);bytes(position,12);present=word(864)!=0;height=scalar(868);return true;}
    bool surface_height(float& height){tag(5);height=scalar(860);return true;}
    bool extent_bounds(wt_sensor::RadarSourceBounds& bounds){tag(6);__builtin_memcpy(&bounds,input+836,24);return true;}
    bool signature(wt_sensor::RadarSourceSignatureRequest& q,wt_sensor::Record& record){tag(7);bytes(&q,104);__builtin_memcpy(&record,input+936,60);if(word(1000))for(unsigned j=0;j<3;++j){float v=-q.incoming[j];__builtin_memcpy(record.bytes+4+j*4,&v,4);}q.projected[3]=q.projected[3]*scalar(996);return true;}
    bool visibility(const unsigned char*,const unsigned char*,const float*,float,float,wt_sensor::RadarReturnVisibility&){return false;}
};
extern "C" unsigned char* test_input(){return input;}
extern "C" unsigned char* test_output(){return output;}
extern "C" void test_evaluate(){using namespace wt_sensor;RadarObservationSamples samples;RadarGateProperties gates;unsigned masks[4];RadarSourceSettings settings{};RadarReturnVisibility seen;RadarReturn result{};Source source;
    __builtin_memcpy(&samples,input+444,264);__builtin_memcpy(&gates,input+336,108);__builtin_memcpy(masks,input+920,16);settings.sensitivity_multiplier=scalar(872);__builtin_memcpy(settings.cross_section,input+876,20);__builtin_memcpy(settings.tree_attenuation,input+896,20);
    settings.numerical={word(720)!=0,word(724)!=0,static_cast<unsigned char>(word(1012)),scalar(1016),scalar(1020)};__builtin_memcpy(&seen,input+1004,8);
    RadarObservationPacket packet{input,&gates,masks,word(916),&samples,{},int(word(708)),word(712)!=0,word(716)!=0,false,.5f};__builtin_memcpy(packet.controls.distance,input+1024,12);__builtin_memcpy(packet.controls.doppler,input+1036,12);__builtin_memcpy(packet.controls.angular,input+1048,8);packet.controls.use_reference=word(1056)!=0;
    unsigned status=unsigned(radar_source_return(packet,settings,seen,result,source));__builtin_memcpy(output,&result,52);__builtin_memcpy(output+52,&seen,8);__builtin_memcpy(output+60,&status,4);__builtin_memcpy(output+64,&source.digest,8);
}
#ifndef __wasm__
#include <cstdio>
int main(int argc,char** argv){if(argc!=3)return 2;FILE* f=std::fopen(argv[1],"rb"),*e=std::fopen(argv[2],"rb");if(!f||!e)return 3;unsigned count=0,failed=0;unsigned char expected[72];while(std::fread(input,1,sizeof(input),f)==sizeof(input)){if(std::fread(expected,1,sizeof(expected),e)!=sizeof(expected))return 4;test_evaluate();if(__builtin_memcmp(expected,output,sizeof(output))){if(failed<8){std::printf("mismatch %u:",count);for(unsigned j=0;j<72;++j)if(output[j]!=expected[j])std::printf(" %u:%02x/%02x",j,output[j],expected[j]);std::puts("");}++failed;}++count;}std::printf("cases=%u mismatches=%u\n",count,failed);std::fclose(f);std::fclose(e);return failed?1:0;}
#endif
