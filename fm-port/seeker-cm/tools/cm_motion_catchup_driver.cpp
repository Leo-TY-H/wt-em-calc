#include "../cm_motion_catchup.h"
#include "../cm_motion_visual.h"
#include "../cm_motion_interpolation.h"
using namespace wt_sensor;
alignas(16) static unsigned char input[288],output[288];
extern "C" unsigned char* test_input(){return input;}extern "C" unsigned char* test_output(){return output;}
static unsigned word(unsigned n){unsigned v;__builtin_memcpy(&v,input+n,4);return v;}static float real(unsigned n){float v;__builtin_memcpy(&v,input+n,4);return v;}
struct Services {
 unsigned properties=0,motion=0,visual=0,hash=0;float target=0,elapsed=0;double warning=0;
 void event(unsigned n){hash=hash*33u+n;}
 void warning_144103ae0(double v){event(1);warning=v;}
 bool properties_slot1b0(){event(2);++properties;return !(word(12)&2) && (!word(24)||properties<word(24));}
 unsigned char motion_slot118(CmBody& body,float target,float step,unsigned char flag){event(3);++motion;if(flag!=1)event(15);body.seed+=0x12345u;
  body.position[0]=body.position[0]+body.velocity[0]*step;if(word(12)&8)body.velocity[1]=real(16);
  if(word(12)&4)return 0;body.time=target;return 1;
 }
 void visual_catchup_141424600(float t,float d){event(4);++visual;target=t;elapsed=d;}
};
extern "C" void test_evaluate(){
 __builtin_memset(output,0,sizeof(output));CmMotionState state{};CmBody previous;__builtin_memcpy(&state.body244,input+40,124);__builtin_memcpy(&previous,input+164,124);state.physics3d8_present=word(12)&1;
 if(word(28)==1){float position[3];cm_visual_position(state.body244.position,state.body244.velocity,previous.position,previous.velocity,real(4),real(0),position);__builtin_memcpy(output,position,12);return;}
 if(word(28)==2){CmBody interpolated;__builtin_memset(&interpolated,0xa5,sizeof(interpolated));if(!cm_interpolate_body(state.body244,previous,real(0),word(32)!=0,interpolated)){output[284]=1;return;}__builtin_memcpy(output,&interpolated,124);return;}
 int maximum;unsigned bits=word(8);__builtin_memcpy(&maximum,&bits,4);CmCatchupWorld world{static_cast<unsigned char>(bool(word(12)&16)),real(4),maximum};Services services;
 cm_motion_catchup(state,previous,world,real(0),services);unsigned counters[4]={world.warning_posted,services.properties,services.motion,services.visual};__builtin_memcpy(output,counters,16);__builtin_memcpy(output+16,&services.target,4);__builtin_memcpy(output+20,&services.elapsed,4);__builtin_memcpy(output+24,&services.warning,8);__builtin_memcpy(output+32,&state.body244,124);__builtin_memcpy(output+156,&previous,124);__builtin_memcpy(output+280,&services.hash,4);
}
#ifndef __wasm__
#include <cstdio>
int main(int argc,char**argv){if(argc!=3)return 2;FILE*f=fopen(argv[1],"rb"),*e=fopen(argv[2],"rb");if(!f||!e)return 2;unsigned n=0,fail=0;unsigned char expected[288];while(fread(input,288,1,f)==1){if(fread(expected,288,1,e)!=1)return 2;test_evaluate();for(unsigned j=0;j<288;++j)if(output[j]!=expected[j]){if(fail<8)printf("case=%u offset=%u actual=%02x expected=%02x\n",n,j,output[j],expected[j]);++fail;break;}++n;}printf("cases=%u mismatches=%u\n",n,fail);return fail?1:0;}
#endif
