#include "../emitter_geometry.h"
// Fixed 32-node transport is a test fixture; production accepts pointer/count.
alignas(8) static unsigned char input[4176],output[2056];
extern "C" unsigned char* test_input(){return input;}
extern "C" unsigned char* test_output(){return output;}
extern "C" void test_evaluate(){
    unsigned count,generation,limit;int valid;
    __builtin_memcpy(&count,input,4);__builtin_memcpy(&valid,input+4,4);__builtin_memcpy(&generation,input+8,4);__builtin_memcpy(&limit,input+12,4);
    wt_sensor::GeometryTreeState state{static_cast<unsigned short>(count),valid,generation};
    float local[512],world[512];unsigned short parents[32];
    __builtin_memcpy(local,input+16,2048);__builtin_memcpy(world,input+2064,2048);__builtin_memcpy(parents,input+4112,64);
    wt_sensor::geometry_update(state,local,parents,world,limit);
    __builtin_memcpy(output,&state.valid_through,4);__builtin_memcpy(output+4,&state.generation,4);__builtin_memcpy(output+8,world,2048);
}
#if !defined(__wasm__)
#include <cstdio>
#include <cstring>
int main(int argc,char** argv){
    if(argc!=3)return 2;auto f=std::fopen(argv[1],"rb"),e=std::fopen(argv[2],"rb");if(!f || !e)return 2;
    unsigned n=0,failed=0;unsigned char expected[2056];size_t got;
    while((got=std::fread(input,1,4176,f))!=0){
        if(got!=4176 || std::fread(expected,1,2056,e)!=2056)return 3;
        test_evaluate();if(std::memcmp(expected,output,2056)){if(failed<8)std::printf("mismatch %u\n",n);++failed;}++n;
    }
    if(std::ferror(f) || std::fgetc(e)!=EOF || std::ferror(e))return 3;
    std::fclose(f);std::fclose(e);std::printf("cases=%u failures=%u\n",n,failed);return failed?1:0;
}
#endif
