#include "../optical_sun.h"
using namespace wt_sensor;
alignas(8) static unsigned char input[1180],output[280],ray_trace[40];static u32 rays;
static u32 word(unsigned off){u32 v;__builtin_memcpy(&v,input+off,4);return v;}
static float scalar(unsigned off){float v;__builtin_memcpy(&v,input+off,4);return v;}
static bool sample(void*,unsigned index,const float*,float,float,signed char,signed char&,BandCache&,BandOutput& out){__builtin_memcpy(&out,input+352+index*48,40);return word(348+index*48)!=0;}
static int identity(void*,unsigned index){return int(word(392+index*48));}
static bool ray(void*,const float* origin,float* direction,float limit,float scale,float& distance,u32& id){
    ++rays;__builtin_memcpy(ray_trace,origin,12);__builtin_memcpy(ray_trace+12,direction,12);__builtin_memcpy(ray_trace+24,&limit,4);__builtin_memcpy(ray_trace+28,&scale,4);__builtin_memcpy(ray_trace+32,&distance,4);__builtin_memcpy(ray_trace+36,&id,4);
    if(word(1152))__builtin_memcpy(direction,input+1156,12);distance=scalar(1176);id=17;return word(1148)!=0;
}
extern "C" unsigned char* test_input(){return input;}
extern "C" unsigned char* test_output(){return output;}
extern "C" unsigned test_evaluate(){
    unsigned char state[104];float body[11],frame[12],sun_direction[3];__builtin_memcpy(state,input+184,104);__builtin_memcpy(body,input+288,44);__builtin_memcpy(sun_direction,input+1124,12);
    float angles[2]={image_float(state,12),image_float(state,16)};optical_frame(body+3,angles,body,frame);
    SunEnvironment environment{word(1116)!=0,word(1120)!=0,{sun_direction[0],sun_direction[1],sun_direction[2]},word(1136),scalar(1140),scalar(1144),scalar(1168),word(1172)!=0};SunRayService ray_service{nullptr,ray};SunSignal sun;rays=0;__builtin_memset(ray_trace,0xa5,40);
    unsigned status=infrared_sun(input,frame,body,environment,ray_service,sun);if(status)return status;
    signed char part=static_cast<signed char>(word(340));ObservationOutput out{};ObservationServices services{nullptr,word(344),sample,identity};
    u32 accepted=observe_unclustered(input,state,body,scalar(332),word(336)!=0,part,1.f,.0003045864577870816f,out,services,&sun);int selected=part;
    __builtin_memcpy(output,state,104);__builtin_memcpy(output+104,&selected,4);__builtin_memcpy(output+108,&accepted,4);__builtin_memcpy(output+112,&out,100);__builtin_memcpy(output+212,&sun,20);__builtin_memcpy(output+232,&rays,4);__builtin_memcpy(output+236,ray_trace,40);u32 prefixes=1;__builtin_memcpy(output+276,&prefixes,4);return 0;
}
#ifndef __wasm__
#include <cstdio>
#include <cstring>
int main(int argc,char** argv){
    if(argc!=3)return 2;FILE* f=std::fopen(argv[1],"rb");FILE* e=std::fopen(argv[2],"rb");if(!f||!e)return 2;
    unsigned cases=0,fail=0;unsigned char expected[280];
    while(std::fread(input,1,sizeof(input),f)==sizeof(input)){
        if(std::fread(expected,1,sizeof(expected),e)!=sizeof(expected))return 2;if(test_evaluate())return 3;
        if(std::memcmp(output,expected,sizeof(output))){if(fail<8){unsigned j=0;while(output[j]==expected[j])++j;std::fprintf(stderr,"case %u byte %u got %02x expected %02x\n",cases,j,output[j],expected[j]);}++fail;}++cases;
    }
    std::printf("{\"cases\":%u,\"mismatches\":%u}\n",cases,fail);return fail?1:0;
}
#endif
