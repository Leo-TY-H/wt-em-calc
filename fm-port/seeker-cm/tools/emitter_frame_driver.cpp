#include "../emitter_frame.h"
alignas(8) static unsigned char input[80],output[48];
extern "C" unsigned char* test_input(){return input;}
extern "C" unsigned char* test_output(){return output;}
extern "C" void test_evaluate(){
    float matrix[16],offset[3],frame[12];unsigned found;
    __builtin_memcpy(matrix,input,64);__builtin_memcpy(offset,input+64,12);__builtin_memcpy(&found,input+76,4);
    wt_sensor::loaded_emitter_frame(matrix,offset,found!=0,frame);__builtin_memcpy(output,frame,48);
}
#if !defined(__wasm__)
#include <cstdio>
#include <cstring>
int main(int argc,char** argv){
    if(argc!=3)return 2;auto f=std::fopen(argv[1],"rb"),e=std::fopen(argv[2],"rb");if(!f || !e)return 2;
    unsigned n=0,failed=0;unsigned char expected[48];size_t got;
    while((got=std::fread(input,1,80,f))!=0){
        if(got!=80 || std::fread(expected,1,48,e)!=48)return 3;
        test_evaluate();if(std::memcmp(expected,output,48)){if(failed<8)std::printf("mismatch %u\n",n);++failed;}++n;
    }
    if(std::ferror(f) || std::fgetc(e)!=EOF || std::ferror(e))return 3;
    std::fclose(f);std::fclose(e);std::printf("cases=%u failures=%u\n",n,failed);return failed?1:0;
}
#endif
