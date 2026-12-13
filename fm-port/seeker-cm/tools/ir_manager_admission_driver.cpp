#include "../ir_manager_admission.h"
#include "../ir_manager_angular_math.h"
using namespace wt_sensor;
alignas(16) static unsigned char input[1024],output[88];
extern "C" unsigned char* test_input(){return input;}extern "C" unsigned char* test_output(){return output;}
extern "C" void test_evaluate(){
    IrLaunchTables tables{reinterpret_cast<const IrLaunchTablePoint*>(input+436),image_word(input,916),reinterpret_cast<const float*>(input+484),image_word(input,920)};
    IrLaunchEnvelope direct,wrapped;__builtin_memset(&direct,0xa5,32);__builtin_memset(&wrapped,0xa5,32);bool a=false,b=false,c=false;
    unsigned status=ir_launch_tables(tables,image_float(input,960),image_float(input,964),image_float(input,968),image_float(input,972),direct,a);
    if(!status)status=ir_launch_envelope(input,reinterpret_cast<const float*>(input+288),input+344,tables,{image_float(input,924),image_float(input,928)},wrapped,b);
    IrLaunchAngularDispatch dispatch{image_word(input,952)!=0};IrLaunchAngularMath math{&dispatch,ir_launch_tangent_service};
    if(!status)status=ir_launch_direction_admitted(input+344,reinterpret_cast<const float*>(input+300),image_float(input,980),image_float(input,984),math,c);
    float tangent=0.f;if(!status)status=ir_launch_tangent(image_float(input,976),dispatch.fused,tangent);
    __builtin_memcpy(output,&direct,32);__builtin_memcpy(output+32,&wrapped,32);image_word_set(output,64,a);image_word_set(output,68,b);image_word_set(output,72,c);
    image_word_set(output,76,ir_launch_flags(input,input[932]));image_float_set(output,80,tangent);image_word_set(output,84,status);
}
#if !defined(__wasm__)
#include <cstdio>
#include <cstring>
int main(int argc,char** argv){if(argc!=3)return 2;auto a=std::fopen(argv[1],"rb"),b=std::fopen(argv[2],"rb");if(!a||!b)return 2;unsigned count=0,failures=0;unsigned char expected[88];size_t got;
 while((got=std::fread(input,1,sizeof(input),a))!=0){if(got!=sizeof(input)||std::fread(expected,1,sizeof(expected),b)!=sizeof(expected))return 3;test_evaluate();if(std::memcmp(output,expected,sizeof(output))){if(failures<8){std::printf("mismatch %u",count);for(unsigned j=0;j<88;++j)if(output[j]!=expected[j])std::printf(" %u:%02x/%02x",j,output[j],expected[j]);std::puts("");}++failures;}++count;}
 if(std::ferror(a)||std::fgetc(b)!=EOF||std::ferror(b))return 3;std::printf("cases=%u failures=%u\n",count,failures);return failures?1:0;}
#endif
