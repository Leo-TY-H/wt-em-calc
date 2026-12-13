#include "../ir_manager_release_limits.h"
using namespace wt_sensor;
alignas(16) static unsigned char input[160],output[16];static unsigned long long digest;
static unsigned word(unsigned o){unsigned v;__builtin_memcpy(&v,input+o,4);return v;}static float scalar(unsigned o){return fvalue(word(o));}
static void trace(unsigned v){for(unsigned j=0;j<4;++j)digest=(digest^((v>>(j*8))&255))*1099511628211ull;}
struct Services {
 bool selected(unsigned channel,bool kind,signed char slot,bool unavailable,unsigned long long& gun,bool& found){trace(1);trace(channel);trace(kind);trace(unsigned(int(slot)));trace(unavailable);found=input[unavailable?1:0]!=0;gun=found?1:0;return true;}
 bool scalar(unsigned long long,unsigned offset,float& out){unsigned j=offset==0x1a8?0:1;trace(2+j);out=::scalar(8+j*4);return true;}
 bool pair(unsigned long long,unsigned offset,float* out){unsigned j=offset==0x1c0?0:offset==0x1c8?1:2;trace(4+j);out[0]=::scalar(16+j*8);out[1]=::scalar(20+j*8);return true;}
};
static unsigned component(void*,unsigned long long key,bool flag,bool& out){trace(7);trace(unsigned(key));trace(flag);out=input[136+unsigned(key)]!=0;return 0;}
extern "C" unsigned char* test_input(){return input;}extern "C" unsigned char* test_output(){return output;}
extern "C" void test_evaluate(){digest=14695981039346656037ull;Services services;IrReleaseLimits limits;unsigned status=ir_release_limits(word(4),true,static_cast<signed char>(input[3]),limits,services);
 unsigned long long components[4]={0,1,2,3};IrReleaseGearState gear{};gear.descriptor_count=word(120);__builtin_memcpy(&gear.component_count,input+124,4);gear.components=components;gear.component_d0=component;__builtin_memcpy(&gear.flags1860,input+128,8);gear.paramc4=input[140];gear.paramfc=input[141];gear.param134=input[142];gear.param16c=input[143];gear.param1a4=input[144];gear.param1dc=input[145];gear.param214=input[146];
 bool query=false,accepted=false;if(gear.component_count>4)status=2;if(!status)status=ir_release_gear_query(gear,query);
 IrReleaseFlightState state{scalar(40),scalar(44),scalar(48),scalar(52)};__builtin_memcpy(&state.field8688,input+56,8);__builtin_memcpy(state.velocity15b0,input+64,24);
 if(!status)accepted=ir_release_flight_admitted(limits,state,{scalar(88),scalar(92),scalar(96)},query);
 unsigned yes=accepted;__builtin_memcpy(output,&yes,4);__builtin_memcpy(output+4,&digest,8);__builtin_memcpy(output+12,&status,4);
}
#if !defined(__wasm__)
#include <cstdio>
#include <cstring>
int main(int argc,char** argv){if(argc!=3)return 2;auto a=std::fopen(argv[1],"rb"),b=std::fopen(argv[2],"rb");if(!a||!b)return 2;unsigned count=0,failures=0;unsigned char expected[16];size_t got;
 while((got=std::fread(input,1,sizeof(input),a))!=0){if(got!=sizeof(input)||std::fread(expected,1,sizeof(expected),b)!=sizeof(expected))return 3;test_evaluate();if(std::memcmp(output,expected,sizeof(output))){if(failures<8){std::printf("mismatch %u",count);for(unsigned j=0;j<16;++j)if(output[j]!=expected[j])std::printf(" %u:%02x/%02x",j,output[j],expected[j]);std::puts("");}++failures;}++count;}
 if(std::ferror(a)||std::fgetc(b)!=EOF||std::ferror(b))return 3;std::printf("cases=%u failures=%u\n",count,failures);return failures?1:0;}
#endif
