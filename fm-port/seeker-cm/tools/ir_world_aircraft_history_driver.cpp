#include "../ir_world_aircraft_history.h"
#include "../optical_observation.h"
using namespace wt_sensor;
alignas(16) static unsigned char input[716],output[604];
static_assert(sizeof(IrAircraftPoseTimeline)==600,"History fixture image");
extern "C" unsigned char* test_input(){return input;}extern "C" unsigned char* test_output(){return output;}
extern "C" void test_evaluate(){
    IrAircraftPoseTimeline timeline;IrAircraftHistoryPublish q{};double a[3],b[3];__builtin_memcpy(&timeline,input,600);__builtin_memcpy(&q.time,input+600,8);__builtin_memcpy(q.position,input+608,24);__builtin_memcpy(q.velocity,input+632,12);__builtin_memcpy(q.quaternion,input+644,16);q.physics_flags_a0bc=image_word(input,660);q.physics8308=static_cast<unsigned char>(image_word(input,664));__builtin_memcpy(a,input+668,24);__builtin_memcpy(b,input+692,24);q.physics8870=a;q.physics15e0=b;
    unsigned result=ir_aircraft_history_publish(timeline,q);__builtin_memcpy(output,&timeline,600);image_word_set(output,600,result);
}
#if !defined(__wasm__)
#include <cstdio>
#include <cstring>
int main(int argc,char** argv){if(argc!=3)return 2;auto a=std::fopen(argv[1],"rb"),b=std::fopen(argv[2],"rb");if(!a||!b)return 2;unsigned count=0,failures=0;unsigned char expected[604];size_t got;
    while((got=std::fread(input,1,sizeof(input),a))!=0){if(got!=sizeof(input)||std::fread(expected,1,sizeof(expected),b)!=sizeof(expected))return 3;test_evaluate();if(std::memcmp(output,expected,sizeof(output))){if(failures<8){std::printf("mismatch %u",count);for(unsigned j=0;j<604;++j)if(output[j]!=expected[j])std::printf(" %u:%02x/%02x",j,output[j],expected[j]);std::puts("");}++failures;}++count;}
    if(std::ferror(a)||std::fgetc(b)!=EOF||std::ferror(b))return 3;std::printf("cases=%u failures=%u\n",count,failures);return failures?1:0;}
#endif
