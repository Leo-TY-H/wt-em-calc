#include "../projectile_max_signature.h"
using namespace wt_sensor;
alignas(16) static unsigned char input[1544],output[8];
static unsigned word(unsigned at){unsigned v;__builtin_memcpy(&v,input+at,4);return v;}
static float scalar(unsigned at){float v;__builtin_memcpy(&v,input+at,4);return v;}
extern "C" unsigned char* test_input(){return input;}
extern "C" unsigned char* test_output(){return output;}
extern "C" void test_evaluate(){
    Query q;__builtin_memcpy(&q,input+472,100);q.radius=scalar(12);q.include_own=(input[28]&input[29])^1;
    ProjectileMotor motors[4];__builtin_memcpy(motors,input+56,416);ThermalSettings thermal;ThermalRow rows[4];
    __builtin_memcpy(&thermal,input+1472,20);__builtin_memcpy(rows,input+1492,48);
    float result=0.f;unsigned status=0;
    if(0x1au>>(q.family&31)&1)status=rocket_max_signature(input+572,q,motors,word(36),word(20),scalar(24),&thermal,rows,word(1540),false,result);
    __builtin_memcpy(output,&status,4);__builtin_memcpy(output+4,&result,4);
}
#ifndef __wasm__
#include <cstdio>
#include <cstring>
int main(int argc,char** argv){
    if(argc!=3)return 2;auto f=std::fopen(argv[1],"rb"),e=std::fopen(argv[2],"rb");if(!f||!e)return 2;
    unsigned count=0,failed=0;unsigned char expected[8];size_t n;
    while((n=std::fread(input,1,1544,f))){if(n!=1544||std::fread(expected,1,8,e)!=8)return 3;test_evaluate();
        if(std::memcmp(output,expected,8)){if(failed<8){unsigned j=0;while(output[j]==expected[j])++j;std::printf("case %u byte %u got %02x expected %02x\n",count,j,output[j],expected[j]);}++failed;}++count;}
    if(std::ferror(f)||std::ferror(e)||std::fgetc(e)!=EOF)return 3;std::printf("cases=%u failures=%u\n",count,failed);return failed?1:0;
}
#endif
