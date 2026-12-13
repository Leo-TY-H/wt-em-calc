#include "../cm_factory_launch.h"
#include "cm-launch-table.h"
using namespace wt_sensor;
alignas(16) static unsigned char input[64],output[32];
extern "C" unsigned char* test_input(){return input;}extern "C" unsigned char* test_output(){return output;}
static unsigned word(unsigned n){unsigned v;__builtin_memcpy(&v,input+n,4);return v;}static float real(unsigned n){float v;__builtin_memcpy(&v,input+n,4);return v;}
struct Math: CmAttachmentMath {unsigned code=0,count=0;bool sine(float x,bool f,float&out){++count;code=(code<<4)|1;return CmAttachmentMath::sine(x,f,out);}bool cosine(float x,bool f,float&out){++count;code=(code<<4)|2;return CmAttachmentMath::cosine(x,f,out);}};
extern "C" void test_evaluate(){
 float table[512],q[4];for(unsigned j=0;j<512;++j)__builtin_memcpy(table+j,cm_launch_table_bits+j,4);__builtin_memcpy(q,input+20,16);unsigned seed=word(12);Math math;
 unsigned status;
 if(word(56)&0x80000000u){float velocity[3];__builtin_memcpy(velocity,input+36,12);CmLaunchVelocityProperties properties{(word(56)>>8)&7u,real(48),static_cast<unsigned char>(word(56)&1),real(52),real(0),real(60)};status=cm_launch_velocity_with_math(properties,q,real(4),word(8),seed,table,bool(word(16)),velocity,math)?0:2;__builtin_memcpy(q,velocity,12);q[3]=0.f;}
 else status=cm_launch_quaternion_with_math(real(0),real(4),word(8),seed,table,bool(word(16)),q,math)?0:2;
 __builtin_memcpy(output,&status,4);__builtin_memcpy(output+4,&seed,4);__builtin_memcpy(output+8,q,16);__builtin_memcpy(output+24,&math.code,4);__builtin_memcpy(output+28,&math.count,4);
}
#ifndef __wasm__
#include <cstdio>
int main(int argc,char**argv){if(argc!=3)return 2;FILE*f=fopen(argv[1],"rb"),*e=fopen(argv[2],"rb");if(!f||!e)return 2;unsigned n=0,fail=0;unsigned char expected[32];while(fread(input,64,1,f)==1){if(fread(expected,32,1,e)!=1)return 2;test_evaluate();for(unsigned j=0;j<32;++j)if(output[j]!=expected[j]){if(fail<8)printf("case=%u offset=%u actual=%02x expected=%02x\n",n,j,output[j],expected[j]);++fail;break;}++n;}printf("cases=%u mismatches=%u\n",n,fail);return fail?1:0;}
#endif
