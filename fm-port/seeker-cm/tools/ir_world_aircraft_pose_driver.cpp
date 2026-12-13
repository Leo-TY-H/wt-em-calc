#include "../ir_world_aircraft_pose.h"
#include "../optical_observation.h"
using namespace wt_sensor;
alignas(16) static unsigned char input[280],output[96];
extern "C" unsigned char* test_input(){return input;}extern "C" unsigned char* test_output(){return output;}
extern "C" void test_evaluate(){
    IrAircraftPoseRecord records[4];__builtin_memcpy(records,input,256);IrAircraftPoseHistory h{records,image_word(input,268),image_word(input,256),image_word(input,260),image_word(input,264)};
    IrAircraftCurrentPose current{};IrAircraftPoseResult result{};CandidatePose candidate{};float time=image_float(input,272);bool fused=image_word(input,276)!=0;
    unsigned status=ir_aircraft_pose(h,current,double(time),fused,result);if(!status)status=ir_aircraft_candidate_pose(h,current,time,fused,candidate);
    __builtin_memcpy(output,result.position,24);__builtin_memcpy(output+24,result.velocity,12);__builtin_memcpy(output+36,result.quaternion,16);__builtin_memcpy(output+52,&candidate,40);image_word_set(output,92,status);
}
#if !defined(__wasm__)
#include <cstdio>
#include <cstring>
int main(int argc,char** argv){if(argc!=3)return 2;auto a=std::fopen(argv[1],"rb"),b=std::fopen(argv[2],"rb");if(!a||!b)return 2;unsigned count=0,failures=0;unsigned char expected[96];size_t got;
    while((got=std::fread(input,1,sizeof(input),a))!=0){if(got!=sizeof(input)||std::fread(expected,1,sizeof(expected),b)!=sizeof(expected))return 3;test_evaluate();if(std::memcmp(output,expected,sizeof(output))){if(failures<8){std::printf("mismatch %u",count);for(unsigned j=0;j<96;++j)if(output[j]!=expected[j])std::printf(" %u:%02x/%02x",j,output[j],expected[j]);std::puts("");}++failures;}++count;}
    if(std::ferror(a)||std::fgetc(b)!=EOF||std::ferror(b))return 3;std::printf("cases=%u failures=%u\n",count,failures);return failures?1:0;}
#endif
