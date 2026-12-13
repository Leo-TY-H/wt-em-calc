#include "../optical_modes.h"
using namespace wt_sensor;
alignas(8) static unsigned char input[572],output[336],trace[112];static u32 calls;
static u32 word(unsigned off){u32 v;__builtin_memcpy(&v,input+off,4);return v;}
static float scalar(unsigned off){float v;__builtin_memcpy(&v,input+off,4);return v;}
extern "C" unsigned char* test_input(){return input;}
extern "C" unsigned char* test_output(){return output;}
static bool observe(void*,unsigned char* state,const float*,float dt,bool collect,bool query,bool surface,signed char& part,ObservationOutput& out){
    ++calls;__builtin_memcpy(trace,state,104);__builtin_memcpy(trace+104,&dt,4);trace[108]=collect;trace[109]=query;trace[110]=surface;trace[111]=static_cast<unsigned char>(part);
    __builtin_memcpy(out.measurement,input+448,12);out.strength=scalar(460);out.directional=word(464);__builtin_memcpy(out.auxiliary,input+472,12);
    image_float_set(state,56,scalar(468));image_float_set(state,84,scalar(484));image_float_set(state,92,scalar(488));__builtin_memcpy(state+96,input+492,4);image_word_set(state,88,word(496));part=static_cast<signed char>(word(500));
    out.count=collect?word(504):0;if(out.count)__builtin_memcpy(out.reports,input+508,out.count*8);if(word(444))state[60]=0;return word(444)!=0;
}
extern "C" unsigned test_evaluate(){
    unsigned char state[104];float old_body[11],body[11];OpticalDesignation d;OpticalModeOutput out;
    __builtin_memcpy(state,input+184,104);__builtin_memcpy(old_body,input+288,44);__builtin_memcpy(body,input+332,44);__builtin_memcpy(&d,input+376,28);
    __builtin_memset(&out,0xa5,sizeof(out));__builtin_memcpy(out.angles,input+432,8);signed char part=static_cast<signed char>(word(440));calls=0;__builtin_memset(trace,0xa5,112);
    OpticalModeSettings settings{word(420)!=0,word(424)!=0,scalar(428)};OpticalModeServices services{nullptr,observe};
    unsigned status=optical_mode_update(input,state,old_body,body,word(404),d,word(408),word(412)!=0,word(416)!=0,part,settings,out,services);if(status)return status;
    __builtin_memcpy(output,state,104);__builtin_memcpy(output+104,out.angles,8);__builtin_memcpy(output+112,out.rate,12);u32 tracking=out.tracking;__builtin_memcpy(output+124,&tracking,4);
    __builtin_memcpy(output+128,&out.observation.strength,4);__builtin_memcpy(output+132,&out.observation.directional,4);__builtin_memcpy(output+136,&out.observation.count,4);__builtin_memcpy(output+140,out.observation.auxiliary,12);__builtin_memcpy(output+152,out.observation.reports,64);
    int signed_part=part;__builtin_memcpy(output+216,&signed_part,4);__builtin_memcpy(output+220,&calls,4);__builtin_memcpy(output+224,trace,112);return 0;
}
#ifndef __wasm__
#include <cstdio>
#include <cstring>
int main(int argc,char** argv){
    if(argc!=3)return 2;FILE* f=std::fopen(argv[1],"rb");FILE* e=std::fopen(argv[2],"rb");if(!f||!e)return 2;
    unsigned cases=0,fail=0;unsigned char expected[336];
    while(std::fread(input,1,sizeof(input),f)==sizeof(input)){
        if(std::fread(expected,1,sizeof(expected),e)!=sizeof(expected))return 2;if(test_evaluate())return 3;
        if(std::memcmp(output,expected,sizeof(output))){if(fail<8){unsigned j=0;while(output[j]==expected[j])++j;std::fprintf(stderr,"case %u byte %u got %02x expected %02x\n",cases,j,output[j],expected[j]);}++fail;}++cases;
    }
    std::printf("{\"cases\":%u,\"mismatches\":%u}\n",cases,fail);return fail?1:0;
}
#endif
