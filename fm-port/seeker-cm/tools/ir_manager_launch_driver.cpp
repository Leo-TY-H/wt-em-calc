#include "../ir_manager_launch.h"
using namespace wt_sensor;
alignas(16) static unsigned char input[1484],output[576];static unsigned long long digest;
static unsigned word(unsigned o){return image_word(input,o);}static float scalar(unsigned o){return image_float(input,o);}
static void trace(const void* p,unsigned n){auto bytes=static_cast<const unsigned char*>(p);for(unsigned i=0;i<n;++i)digest=(digest^bytes[i])*1099511628211ull;}
static bool ray(void*,const float* origin,const float* direction,float maximum,float scale,float& distance,unsigned& identity){
    unsigned t=1;trace(&t,4);trace(origin,12);trace(direction,12);trace(&maximum,4);trace(&scale,4);trace(&distance,4);distance=scalar(1476);identity=17;return word(1472)!=0;
}
static unsigned channel(void*,unsigned char tag,bool value){unsigned t=2;trace(&t,4);trace(&tag,1);unsigned char flag=value;trace(&flag,1);return 0;}
extern "C" unsigned char* test_input(){return input;}extern "C" unsigned char* test_output(){return output;}
extern "C" void test_evaluate(){
    digest=14695981039346656037ull;unsigned char state[560];float body[14];__builtin_memcpy(state,input,560);__builtin_memcpy(body,input+1412,56);unsigned seed=word(1468);
    IrManagerLaunchServices services{{nullptr,ray,scalar(1480)},nullptr,channel};
    unsigned result=ir_manager_launch(input+560,input+1092,input+1276,state,sizeof(state),body,seed,services);
    __builtin_memcpy(output,state,560);image_word_set(output,560,seed);__builtin_memcpy(output+564,&digest,8);image_word_set(output,572,result);
}
#if !defined(__wasm__)
#include <cstdio>
#include <cstring>
int main(int argc,char** argv){if(argc!=3)return 2;auto a=std::fopen(argv[1],"rb"),b=std::fopen(argv[2],"rb");if(!a||!b)return 2;unsigned count=0,failures=0;unsigned char expected[576];size_t got;
    while((got=std::fread(input,1,sizeof(input),a))!=0){if(got!=sizeof(input)||std::fread(expected,1,sizeof(expected),b)!=sizeof(expected))return 3;test_evaluate();if(std::memcmp(output,expected,sizeof(output))){if(failures<8){std::printf("mismatch %u",count);for(unsigned j=0;j<576;++j)if(output[j]!=expected[j])std::printf(" %u:%02x/%02x",j,output[j],expected[j]);std::puts("");}++failures;}++count;}
    if(std::ferror(a)||std::fgetc(b)!=EOF||std::ferror(b))return 3;std::printf("cases=%u failures=%u\n",count,failures);return failures?1:0;}
#endif
