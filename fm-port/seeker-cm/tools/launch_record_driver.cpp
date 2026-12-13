#include "../launch_record.h"
alignas(8) static unsigned char input[488],output[252];
static unsigned word(unsigned offset){unsigned v;__builtin_memcpy(&v,input+offset,4);return v;}
static float real(unsigned offset){float v;__builtin_memcpy(&v,input+offset,4);return v;}
extern "C" unsigned char* test_input(){return input;}
extern "C" unsigned char* test_output(){return output;}
extern "C" void test_evaluate(){
    wt_sensor::LaunchRecordInputs p{};
    p.owner_status=input[4];p.context_flag=input[5];p.token=input[6];p.context_secondary_flag=input[7];
    p.special_flag=input[8];p.rocket=(input[9]&1)!=0;p.native_gun_class=input[10]!=0;p.selected_property_valid=input[11]!=0;
    p.launcher_group=word(12);p.launcher_index=word(16);p.fallback_property=word(20);p.selected_property=word(24);
    p.synchronized_count=wt_sensor::signed_word(word(28));p.total_count=wt_sensor::signed_word(word(32));
    __builtin_memcpy(p.owner_frame,input+36,48);__builtin_memcpy(p.attachment,input+84,48);
    __builtin_memcpy(p.rate,input+132,12);__builtin_memcpy(p.velocity,input+144,12);__builtin_memcpy(p.extra_omega,input+156,12);
    __builtin_memcpy(p.mount_basis,input+168,36);__builtin_memcpy(p.mount_velocity,input+204,12);__builtin_memcpy(p.surface_velocity,input+216,12);
    p.time=real(228);p.perturbation=real(232);p.context_scalar=real(236);
    unsigned seed=word(0);__builtin_memcpy(output+4,input+240,248);
    if(input[9]&2){unsigned long long allocator;__builtin_memcpy(&allocator,input+240+0x90,8);wt_sensor::initialize_launch_record(output+4,allocator);}
    wt_sensor::build_launch_record(p,seed,output+4);__builtin_memcpy(output,&seed,4);
}
#if !defined(__wasm__)
#include <cstdio>
#include <cstring>
int main(int argc,char** argv){
    if(argc!=3)return 2;auto f=std::fopen(argv[1],"rb"),e=std::fopen(argv[2],"rb");if(!f || !e)return 2;
    unsigned n=0,failed=0;unsigned char expected[252];size_t got;
    while((got=std::fread(input,1,488,f))!=0){
        if(got!=488 || std::fread(expected,1,252,e)!=252)return 3;
        test_evaluate();if(std::memcmp(expected,output,252)){if(failed<8)std::printf("mismatch %u\n",n);++failed;}++n;
    }
    if(std::ferror(f) || std::fgetc(e)!=EOF || std::ferror(e))return 3;
    std::fclose(f);std::fclose(e);std::printf("cases=%u failures=%u\n",n,failed);return failed?1:0;
}
#endif
