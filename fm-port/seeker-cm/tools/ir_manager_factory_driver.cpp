#include "../ir_manager_factory.h"
#include "../ir_manager_commands.h"
using namespace wt_sensor;
alignas(16) static unsigned char input[2200],output[904];
extern "C" unsigned char* test_input(){return input;}extern "C" unsigned char* test_output(){return output;}
extern "C" void test_evaluate(){
    IrPrelaunchState pre{};IrManagerFlightImage flight{};__builtin_memcpy(pre.bytes,input+880,280);__builtin_memcpy(flight.bytes,input+1160,616);
    unsigned status=ir_prelaunch_factory(input,880,0x10000000ull,pre);IrPrelaunchContext context{};__builtin_memcpy(context.flight.body,input+1792,56);context.inputcc=input[2196];context.inputcd=input[2197];
    if(image_word(input,2172)&4){image_word_set(pre.bytes,0x58,image_word(input,880+0x58));pre.bytes[0x110]=input[880+0x110];}
    IrWorldDesignation records[4];__builtin_memcpy(records,input+1848,320);context.flight.designations=records;context.flight.designation_count=image_word(input,2168);
    IrPrelaunchCommandSettings settings{image_word(input,2180),image_word(input,2184),image_float(input,2188),{nullptr,nullptr,true,image_float(input,2192)}};
    if(context.flight.designation_count>4)status=2;
    if(!status && (image_word(input,2172)&1))status=ir_prelaunch_request(input,input+pre.property_offset,pre,context,settings);
    if(!status && (image_word(input,2172)&2))status=ir_prelaunch_set_enabled(input,input+pre.property_offset,pre,image_word(input,2176)!=0,context.flight.body,records,context.flight.designation_count,settings);
    if(!status)status=ir_manager_factory(input,880,input+pre.property_offset,pre,{0x146d99f18ull,0x10000000ull,0x10000000ull+pre.property_offset},flight);
    if(!status)ir_manager_set_activation(flight.bytes,input+1776);
    __builtin_memcpy(output,pre.bytes,280);image_word_set(output,280,pre.property_offset);__builtin_memcpy(output+284,flight.bytes,616);image_word_set(output,900,status);
}
#if !defined(__wasm__)
#include <cstdio>
#include <cstring>
int main(int argc,char** argv){if(argc!=3)return 2;auto a=std::fopen(argv[1],"rb"),b=std::fopen(argv[2],"rb");if(!a||!b)return 2;unsigned count=0,failures=0;unsigned char expected[904];size_t got;
    while((got=std::fread(input,1,sizeof(input),a))!=0){if(got!=sizeof(input)||std::fread(expected,1,sizeof(expected),b)!=sizeof(expected))return 3;test_evaluate();if(std::memcmp(output,expected,sizeof(output))){if(failures<8){std::printf("mismatch %u",count);for(unsigned j=0;j<904;++j)if(output[j]!=expected[j])std::printf(" %u:%02x/%02x",j,output[j],expected[j]);std::puts("");}++failures;}++count;}
    if(std::ferror(a)||std::fgetc(b)!=EOF||std::ferror(b))return 3;std::printf("cases=%u failures=%u\n",count,failures);return failures?1:0;}
#endif
