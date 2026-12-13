#include "../countermeasure_classification.h"
static unsigned char input[852],output[8];
extern "C" unsigned char* test_input(){return input;}
extern "C" unsigned char* test_output(){return output;}
extern "C" void test_evaluate(){
    wt_sensor::CountermeasureCounts initial;
    __builtin_memcpy(&initial,input+844,8);
    auto result=wt_sensor::classify_countermeasure(input,initial);
    __builtin_memcpy(output,&result,8);
}
#if !defined(__wasm__)
#include <cstdio>
#include <cstring>
int main(int argc,char** argv){
    if(argc!=3)return 2;
    auto f=std::fopen(argv[1],"rb"),e=std::fopen(argv[2],"rb");
    if(!f || !e)return 2;
    unsigned count=0,failed=0;unsigned char expected[8];size_t got;
    while((got=std::fread(input,1,852,f))!=0){
        if(got!=852 || std::fread(expected,1,8,e)!=8)return 3;
        test_evaluate();++count;
        if(std::memcmp(expected,output,8)){if(failed<8)std::printf("mismatch %u\n",count-1);++failed;}
    }
    if(std::ferror(f) || std::fgetc(e)!=EOF || std::ferror(e))return 3;
    std::fclose(f);std::fclose(e);
    std::printf("cases=%u failures=%u\n",count,failed);return failed?1:0;
}
#endif
