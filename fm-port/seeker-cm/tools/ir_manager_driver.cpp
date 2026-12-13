#include "../ir_manager.h"
using namespace wt_sensor;
alignas(16) static unsigned char input[1864],output[396];static unsigned long long digest;
static unsigned word(unsigned o){return image_word(input,o);}static float scalar(unsigned o){return image_float(input,o);}
static void trace(const void* p,unsigned n){auto bytes=static_cast<const unsigned char*>(p);for(unsigned i=0;i<n;++i)digest=(digest^bytes[i])*1099511628211ull;}
static void tag(unsigned v){trace(&v,4);}
static unsigned seeker(void*,unsigned char* state,const float* old,const float* body,unsigned mode,const OpticalDesignation& d,bool query,bool suppress,float time,signed char& part,OpticalModeOutput& out){
    tag(1);trace(state,104);trace(old,44);trace(body,44);trace(&mode,4);trace(&d,28);unsigned char flags[2]={static_cast<unsigned char>(query),static_cast<unsigned char>(suppress)};trace(flags,2);trace(&time,4);trace(&part,1);
    __builtin_memcpy(state,input+1556,104);__builtin_memcpy(out.angles,input+1660,8);__builtin_memcpy(out.rate,input+1668,12);__builtin_memcpy(&out.observation,input+1680,100);out.tracking=word(1780)!=0;part=static_cast<signed char>(word(1784));return 0;
}
static void orientation(void*,const IrOrientationRequest& q,float* fins,float* auxiliary,bool& override){
    tag(2);trace(&q.elapsed,8);trace(q.quaternion,16);trace(q.omega,12);trace(q.angles,8);trace(&q.context_value,8);
    __builtin_memcpy(fins,input+1788,8);__builtin_memcpy(auxiliary,input+1796,8);override=word(1804)!=0;
}
static void guidance(void*,const IrGuidanceRequest& q,float* fins){
    tag(3);trace(&q.elapsed,12);trace(q.position,12);trace(q.quaternion,16);trace(q.velocity,12);trace(q.feedback,12);trace(q.context->field28,16);trace(q.context->field38,16);trace(q.direction,12);trace(q.angular_rate,12);trace(q.navigation,12);trace(&q.dt,4);__builtin_memcpy(fins,input+1808,8);
}
static void propulsion(void*,const IrPropulsionRequest& q,float* factors){tag(4);trace(&q.elapsed,4);trace(q.position,12);trace(q.velocity,12);trace(&q.time_to_hit,12);__builtin_memcpy(factors,input+1816,16);}
extern "C" unsigned char* test_input(){return input;}extern "C" unsigned char* test_output(){return output;}
extern "C" void test_evaluate(){
    digest=14695981039346656037ull;IrManagerState state;__builtin_memcpy(&state,input+716,384);IrManagerContext c{};
    __builtin_memcpy(c.old_body,input+1100,56);__builtin_memcpy(c.body,input+1156,56);c.auxiliary_value=scalar(1212);c.suppress=word(1216)!=0;
    __builtin_memcpy(c.counters,input+1224,8);c.designation_count=word(1232);IrDesignationRecord records[4];__builtin_memcpy(records,input+1236,320);c.designations=records;
    __builtin_memcpy(c.field28,input+1832,16);__builtin_memcpy(c.field38,input+1848,16);
    IrManagerServices service{};service.seeker=seeker;service.orientation=orientation;service.guidance=guidance;service.propulsion=propulsion;
    unsigned result=c.designation_count<=4?ir_manager_update(input,input+532,state,c,scalar(1220),service):2;
    __builtin_memcpy(output,state.bytes,384);__builtin_memcpy(output+384,&digest,8);image_word_set(output,392,result);
}
#if !defined(__wasm__)
#include <cstdio>
#include <cstring>
int main(int argc,char** argv){if(argc!=3)return 2;auto a=std::fopen(argv[1],"rb"),b=std::fopen(argv[2],"rb");if(!a||!b)return 2;unsigned count=0,failures=0;unsigned char expected[396];size_t got;
    while((got=std::fread(input,1,sizeof(input),a))!=0){if(got!=sizeof(input)||std::fread(expected,1,sizeof(expected),b)!=sizeof(expected))return 3;test_evaluate();if(std::memcmp(output,expected,sizeof(output))){if(failures<8){std::printf("mismatch %u",count);for(unsigned j=0;j<396;++j)if(output[j]!=expected[j])std::printf(" %u:%02x/%02x",j,output[j],expected[j]);std::puts("");}++failures;}++count;}
    if(std::ferror(a)||std::fgetc(b)!=EOF||std::ferror(b))return 3;std::printf("cases=%u failures=%u\n",count,failures);return failures?1:0;}
#endif
