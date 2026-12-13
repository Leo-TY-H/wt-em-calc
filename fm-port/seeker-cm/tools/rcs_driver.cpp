#include "../projectile_rcs.h"
static unsigned char input[20],output[8];
extern "C" unsigned char* test_input(){return input;}
extern "C" unsigned char* test_output(){return output;}
extern "C" void test_evaluate(){
    float values[4],result;unsigned dispatch;
    __builtin_memcpy(values,input,16);__builtin_memcpy(&dispatch,input+16,4);
    __builtin_memset(&result,0xa5,4);
    unsigned ok=wt_sensor::projectile_body_rcs(values[0],values[1],values[2],values[3],dispatch!=0,result);
    __builtin_memcpy(output,&ok,4);__builtin_memcpy(output+4,&result,4);
}
#if !defined(__wasm__)
#include <cstdio>
#include <cstring>
int main(int argc,char** argv){
    if(argc!=3)return 2;
    auto f=std::fopen(argv[1],"rb"),e=std::fopen(argv[2],"rb");if(!f || !e)return 2;
    unsigned count=0,failed=0;unsigned char expected[8];size_t got;
    while((got=std::fread(input,1,20,f))!=0){
        if(got!=20 || std::fread(expected,1,8,e)!=8)return 3;
        test_evaluate();++count;
        if(std::memcmp(expected,output,8)){if(failed<8)std::printf("mismatch %u\n",count-1);++failed;}
    }
    if(std::ferror(f) || std::fgetc(e)!=EOF || std::ferror(e))return 3;
    std::fclose(f);std::fclose(e);std::printf("cases=%u failures=%u\n",count,failed);return failed?1:0;
}
#endif
