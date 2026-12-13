#include "../ir_manager_prelaunch.h"
using namespace wt_sensor;
alignas(16) static unsigned char input[2460],output[296];static unsigned long long digest;static unsigned calls;
static unsigned word(unsigned o){return image_word(input,o);}static float scalar(unsigned o){return image_float(input,o);}
static void trace(const void* p,unsigned n){auto bytes=static_cast<const unsigned char*>(p);for(unsigned i=0;i<n;++i)digest=(digest^bytes[i])*1099511628211ull;}
static bool ready(void*){unsigned t=1;trace(&t,4);return word(940)!=0;}
static unsigned seeker(void*,const unsigned char* properties,unsigned char* state,const float* old,const float* body,unsigned mode,const OpticalDesignation& d,bool query,bool suppress,float time,signed char& part,OpticalModeOutput& out,unsigned additional){
    if(calls>=5)return 2;unsigned t=2,offset=unsigned(properties-input);trace(&t,4);trace(&offset,4);unsigned char raw[104];__builtin_memcpy(raw,state,104);__builtin_memset(raw,0,8);trace(raw,104);trace(old,44);trace(body,44);trace(&mode,4);trace(&d,28);
    unsigned char flags[2]={static_cast<unsigned char>(query),static_cast<unsigned char>(suppress)};trace(flags,2);trace(&time,4);trace(&part,1);trace(&additional,4);
    unsigned at=1300+(calls++)*232;__builtin_memcpy(state,input+at,104);__builtin_memcpy(out.angles,input+at+104,8);__builtin_memcpy(out.rate,input+at+112,12);out.tracking=word(at+124)!=0;__builtin_memcpy(&out.observation,input+at+128,100);part=static_cast<signed char>(word(at+228));return 0;
}
extern "C" unsigned char* test_input(){return input;}extern "C" unsigned char* test_output(){return output;}
extern "C" void test_evaluate(){
    digest=14695981039346656037ull;calls=0;IrPrelaunchState state{};__builtin_memcpy(state.bytes,input+532,280);state.property_offset=word(812);
    IrPrelaunchContext c{};__builtin_memcpy(c.flight.old_body,input+816,56);__builtin_memcpy(c.flight.body,input+872,56);c.flight.auxiliary_value=scalar(928);c.flight.suppress=word(932)!=0;c.flight.provider_present=word(936)!=0;c.context_identity=word(944);c.selector=word(948);c.inputcc=static_cast<unsigned char>(word(952));
    IrWorldDesignation records[4];__builtin_memcpy(records,input+956,320);c.flight.designations=records;c.flight.designation_count=word(1276);
    IrPrelaunchSettings settings{word(1280),scalar(1284),scalar(1288),input[1292],input[1293]};IrPrelaunchServices services{};services.provider_ready=ready;services.aim.lag_limit_present=true;services.aim.lag_limit=scalar(1296);services.seeker=seeker;
    unsigned result=c.flight.designation_count>4?2:ir_manager_prelaunch(input,state,c,settings,services);
    __builtin_memcpy(output,state.bytes,280);image_word_set(output,280,state.property_offset);__builtin_memcpy(output+284,&digest,8);image_word_set(output,292,result);
}
#if !defined(__wasm__)
#include <cstdio>
#include <cstring>
int main(int argc,char** argv){if(argc!=3)return 2;auto a=std::fopen(argv[1],"rb"),b=std::fopen(argv[2],"rb");if(!a||!b)return 2;unsigned count=0,failures=0;unsigned char expected[296];size_t got;
    while((got=std::fread(input,1,sizeof(input),a))!=0){if(got!=sizeof(input)||std::fread(expected,1,sizeof(expected),b)!=sizeof(expected))return 3;test_evaluate();if(std::memcmp(output,expected,sizeof(output))){if(failures<8){std::printf("mismatch %u",count);for(unsigned j=0;j<296;++j)if(output[j]!=expected[j])std::printf(" %u:%02x/%02x",j,output[j],expected[j]);std::puts("");}++failures;}++count;}
    if(std::ferror(a)||std::fgetc(b)!=EOF||std::ferror(b))return 3;std::printf("cases=%u failures=%u\n",count,failures);return failures?1:0;}
#endif
