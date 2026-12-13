#include "../optical_observation.h"
using namespace wt_sensor;
alignas(8) static unsigned char input[1116],output[212];
static unsigned word(unsigned off){unsigned v;__builtin_memcpy(&v,input+off,4);return v;}
static bool sample(void*,unsigned index,const float*,float,float,signed char,signed char&,BandCache&,BandOutput& out){
    __builtin_memcpy(&out,input+352+index*48,40);return word(348+index*48)!=0;
}
static int identity(void*,unsigned index){return int(word(392+index*48));}
extern "C" unsigned char* test_input(){return input;}
extern "C" unsigned char* test_output(){return output;}
extern "C" unsigned test_evaluate(){
    unsigned char state[104];__builtin_memcpy(state,input+184,104);float body[11],dt;__builtin_memcpy(body,input+288,44);__builtin_memcpy(&dt,input+332,4);
    signed char part=static_cast<signed char>(word(340));ObservationOutput out{};ObservationServices services{nullptr,word(344),sample,identity};
    unsigned result=observe_unclustered(input,state,body,dt,word(336)!=0,part,1.f,.0003045864577870816f,out,services);
    int selected=part;__builtin_memcpy(output,state,104);__builtin_memcpy(output+104,&selected,4);__builtin_memcpy(output+108,&result,4);__builtin_memcpy(output+112,&out,100);return result;
}
#ifndef __wasm__
#include <cstdio>
#include <cstring>
int main(int argc,char** argv){
    if(argc!=3)return 2;FILE* f=std::fopen(argv[1],"rb");FILE* e=std::fopen(argv[2],"rb");if(!f||!e)return 2;
    unsigned cases=0,fail=0;unsigned char expected[212];
    while(std::fread(input,1,sizeof(input),f)==sizeof(input)){
        if(std::fread(expected,1,sizeof(expected),e)!=sizeof(expected))return 2;test_evaluate();
        if(std::memcmp(output,expected,sizeof(output))){if(fail<8){unsigned j=0;while(output[j]==expected[j])++j;std::fprintf(stderr,"case %u byte %u got %02x expected %02x\n",cases,j,output[j],expected[j]);}++fail;}++cases;
    }
    std::printf("{\"cases\":%u,\"mismatches\":%u}\n",cases,fail);return fail?1:0;
}
#endif
