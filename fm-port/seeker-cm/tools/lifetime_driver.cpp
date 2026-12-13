#include "../projectile_lifetime.h"
alignas(8) static unsigned char input[48],output[8];
extern "C" unsigned char* test_input(){return input;}
extern "C" unsigned char* test_output(){return output;}
extern "C" void test_evaluate(){
    wt_sensor::ProjectileLifetime state{};float position[3],now;__builtin_memcpy(&state,input,24);state.expired=input[40];
    __builtin_memcpy(position,input+24,12);__builtin_memcpy(&now,input+36,4);
    unsigned result=wt_sensor::projectile_lifetime_gate(state,position,now),flag=state.expired;
    __builtin_memcpy(output,&result,4);__builtin_memcpy(output+4,&flag,4);
}
#if !defined(__wasm__)
#include <cstdio>
#include <cstring>
int main(int argc,char** argv){
    if(argc!=3)return 2;auto a=std::fopen(argv[1],"rb"),b=std::fopen(argv[2],"rb");if(!a||!b)return 2;
    unsigned n=0,failed=0;unsigned char expected[8];size_t got;
    while((got=std::fread(input,1,48,a))!=0){if(got!=48||std::fread(expected,1,8,b)!=8)return 3;test_evaluate();if(std::memcmp(expected,output,8)){if(failed<8)std::printf("mismatch %u\n",n);++failed;}++n;}
    if(std::ferror(a)||std::fgetc(b)!=EOF||std::ferror(b))return 3;
    std::fclose(a);std::fclose(b);std::printf("cases=%u failures=%u\n",n,failed);return failed?1:0;
}
#endif
