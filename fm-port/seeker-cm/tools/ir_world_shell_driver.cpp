#include "../ir_world_shell_pose.h"
alignas(8) static unsigned char input[128],output[104];
extern "C" unsigned char* test_input(){return input;}
extern "C" unsigned char* test_output(){return output;}
extern "C" void test_evaluate(){
    wt_sensor::IrShellFrame old,current;float time,caliber,length;unsigned fused;
    __builtin_memcpy(&old,input,56);__builtin_memcpy(&current,input+56,56);__builtin_memcpy(&time,input+112,4);__builtin_memcpy(&fused,input+116,4);__builtin_memcpy(&caliber,input+120,4);__builtin_memcpy(&length,input+124,4);
    wt_sensor::CandidatePose pose{};unsigned accepted=wt_sensor::ir_shell_pose(old,current,time,fused!=0,pose);
    float position[3],bounds[6],extent[6];wt_sensor::ir_shell_position(old,current,time,position);wt_sensor::ir_shell_bounds(bounds);wt_sensor::ir_shell_extent_bounds(caliber,length,extent);
    __builtin_memcpy(output,&pose,40);__builtin_memcpy(output+40,position,12);__builtin_memcpy(output+52,bounds,24);__builtin_memcpy(output+76,extent,24);__builtin_memcpy(output+100,&accepted,4);
}
#if !defined(__wasm__)
#include <cstdio>
#include <cstring>
int main(int argc,char** argv){
    if(argc!=3)return 2;auto a=std::fopen(argv[1],"rb"),b=std::fopen(argv[2],"rb");if(!a||!b)return 2;
    unsigned n=0,failures=0;unsigned char expected[104];size_t got;
    while((got=std::fread(input,1,128,a))!=0){if(got!=128||std::fread(expected,1,104,b)!=104)return 3;test_evaluate();if(std::memcmp(expected,output,104)){if(failures<8){std::printf("mismatch %u",n);for(unsigned j=0;j<104;++j)if(output[j]!=expected[j])std::printf(" %u:%02x/%02x",j,output[j],expected[j]);std::puts("");}++failures;}++n;}
    if(std::ferror(a)||std::fgetc(b)!=EOF||std::ferror(b))return 3;std::fclose(a);std::fclose(b);std::printf("cases=%u failures=%u\n",n,failures);return failures?1:0;
}
#endif
