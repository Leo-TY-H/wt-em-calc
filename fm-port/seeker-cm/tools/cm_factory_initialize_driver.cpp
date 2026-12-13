#include "../cm_factory_initialize.h"
using namespace wt_sensor;
alignas(16) static unsigned char input[160],output[160];
extern "C" unsigned char* test_input(){return input;}extern "C" unsigned char* test_output(){return output;}
static unsigned word(unsigned at){unsigned v;__builtin_memcpy(&v,input+at,4);return v;}
static float real(unsigned at){float v;__builtin_memcpy(&v,input+at,4);return v;}
static double dbl(unsigned at){double v;__builtin_memcpy(&v,input+at,8);return v;}
struct Services {
 CmMotionState& motion;CmMotionWorld& world;unsigned count=0;unsigned long long events=0;unsigned option=0,seed=0,frame_hash=0;
 void event(unsigned n){++count;events=(events<<4)|n;}
 void refresh_owner(CmMotionState& state){event(1);state.owner_epoch64=(unsigned(state.owner58)&1u)|world.reference_epoch;}
 unsigned char operated_property_slot1b0(){event(2);return (word(8)&16)?1:0;}
 void attached_initialize_slot8(unsigned char value,const CmInitialFrame&){event(3);option=value;if(word(88))motion.body244.position[0]=123.f;}
 void attached_initialize_slot10(bool,const CmInitialFrame& frame,unsigned value){event(4);seed=value;for(unsigned j=0;j<14;++j){unsigned v;__builtin_memcpy(&v,frame.words+j,4);frame_hash=(frame_hash*33u)^v;}}
 unsigned animation_name_lookup_1400ed210(const char*,unsigned length,unsigned hash){event(5);return length==7 && hash==0xcf6d97acu?word(84):0xbadbad00;}
};
extern "C" void test_evaluate(){
 __builtin_memset(output,0,sizeof(output));CmMotionState motion{};CmMotionWorld world{word(0),0};CmInitializationState state{};unsigned flags=word(8);
 motion.owner58=((flags&1)?0x1000ull:0ull)|((flags>>1)&1);motion.owner_epoch64=word(4);motion.owner.flags58=word(12);motion.owner.side1010=word(16);motion.attached6b8_present=flags&4;
 __builtin_memcpy(&motion.body244,input+96,56);state.side68=0x7f;state.attached_option672=word(20);state.source_seed45c=word(24);state.attached_count6c8=word(28);state.model3e0_present=flags&8;
 CmAttachmentClock clock{bool(word(36)),static_cast<unsigned char>(word(40)),static_cast<unsigned char>(word(44)),bool(word(48)),static_cast<unsigned char>(word(52)),dbl(56),dbl(64),dbl(72)};
 Services services{motion,world};cm_initialize_common(motion,state,clock,world,real(32),services);
 float values[5]={state.elapsed710,state.field71c,motion.birth384,state.clock388,state.lag38c};__builtin_memcpy(output,values,20);output[20]=state.terminal734;output[21]=state.side68;output[22]=services.option;
 __builtin_memcpy(output+24,state.correction400,80);__builtin_memcpy(output+104,&motion.field450,4);__builtin_memcpy(output+108,&state.field454,4);
 unsigned words[4]={state.attached_count6c8,state.animation3e8,motion.owner_epoch64,services.count};__builtin_memcpy(output+112,words,16);__builtin_memcpy(output+128,&services.events,8);__builtin_memcpy(output+136,&services.seed,4);__builtin_memcpy(output+140,&services.frame_hash,4);
}
#ifndef __wasm__
#include <cstdio>
int main(int argc,char**argv){if(argc!=3)return 2;FILE*f=fopen(argv[1],"rb"),*e=fopen(argv[2],"rb");if(!f||!e)return 2;unsigned n=0,fail=0;unsigned char expected[160];while(fread(input,160,1,f)==1){if(fread(expected,160,1,e)!=1)return 2;test_evaluate();for(unsigned j=0;j<160;++j)if(output[j]!=expected[j]){if(fail<8)printf("case=%u offset=%u actual=%02x expected=%02x\n",n,j,output[j],expected[j]);++fail;break;}++n;}printf("cases=%u mismatches=%u\n",n,fail);return fail?1:0;}
#endif
