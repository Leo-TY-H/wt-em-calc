#include "../optical_band.h"
using namespace wt_sensor;
alignas(8) static unsigned char input[652],output[84];
struct Trace { unsigned long long hash; unsigned counters[5]; };
static void bytes(Trace& t,const void* p,unsigned n){auto* b=static_cast<const unsigned char*>(p);for(unsigned i=0;i<n;++i){t.hash^=b[i];t.hash*=1099511628211ull;}}
static void integer(Trace& t,unsigned v){bytes(t,&v,4);}
static void scalar(Trace& t,float v){bytes(t,&v,4);}
static unsigned word(unsigned off){unsigned v;__builtin_memcpy(&v,input+off,4);return v;}
static bool candidate(void* c,u32 mask,float gain,float threshold,float start,float end,BandCandidate& out){
    auto& t=*static_cast<Trace*>(c);integer(t,1);integer(t,mask);scalar(t,gain);scalar(t,threshold);scalar(t,start);scalar(t,end);
    unsigned index=t.counters[0]++;__builtin_memcpy(&out,input+176+index*40,36);return word(172+index*40)!=0;
}
static int count(void* c){auto& t=*static_cast<Trace*>(c);integer(t,2);++t.counters[1];return int(word(636));}
static PartDirection part_direction(void* c,int i,float end){auto& t=*static_cast<Trace*>(c);integer(t,3);integer(t,unsigned(i));scalar(t,end);++t.counters[2];PartDirection v;__builtin_memcpy(&v,input+572+i*16,16);return v;}
static bool ray(void* c,const float* origin,const float* direction,float range,float& distance){
    auto& t=*static_cast<Trace*>(c);integer(t,4);bytes(t,origin,12);bytes(t,direction,12);scalar(t,range);scalar(t,distance);
    unsigned i=t.counters[3]++;return ((word(640)>>(i&31))&1)!=0;
}
static bool visibility(void* c,const float* origin,const float* direction,float range,u32 mask){
    auto& t=*static_cast<Trace*>(c);integer(t,5);bytes(t,origin,12);bytes(t,direction,12);scalar(t,range);integer(t,mask);++t.counters[4];return word(644)!=0;
}
extern "C" unsigned char* test_input(){return input;}
extern "C" unsigned char* test_output(){return output;}
extern "C" unsigned test_evaluate(){
    static_assert(sizeof(BandProperties)==60 && sizeof(BandCandidate)==36 && sizeof(BandOutput)==40 && sizeof(BandCache)==8,"fixture ABI");
    BandProperties p;__builtin_memcpy(&p,input,60);float frame[12];__builtin_memcpy(frame,input+60,48);
    float times[2];__builtin_memcpy(times,input+108,8);signed char part=static_cast<signed char>(word(120));
    BandCache cache;__builtin_memcpy(&cache,input+124,8);BandOutput o;__builtin_memcpy(&o,input+132,40);
    Trace t{14695981039346656037ull,{0,0,0,0,0}};BandServices s{&t,candidate,count,part_direction,ray,visibility};
    unsigned accepted=optical_band(p,frame,times[0],times[1],static_cast<signed char>(word(116)),part,cache,o,s);
    int pi=part;__builtin_memcpy(output,&accepted,4);__builtin_memcpy(output+4,&pi,4);__builtin_memcpy(output+8,&cache,8);
    __builtin_memcpy(output+16,&o,40);__builtin_memcpy(output+56,&t.hash,8);__builtin_memcpy(output+64,t.counters,20);return accepted;
}
#ifndef __wasm__
#include <cstdio>
#include <cstring>
int main(int argc,char** argv){
    if(argc!=3)return 2;FILE* f=std::fopen(argv[1],"rb");FILE* e=std::fopen(argv[2],"rb");if(!f||!e)return 2;
    unsigned cases=0,fail=0;unsigned char expected[84];
    while(std::fread(input,1,sizeof(input),f)==sizeof(input)){
        if(std::fread(expected,1,sizeof(expected),e)!=sizeof(expected))return 2;test_evaluate();
        if(std::memcmp(output,expected,sizeof(output))){if(fail<8){unsigned j=0;while(output[j]==expected[j])++j;std::fprintf(stderr,"case %u byte %u got %02x expected %02x\n",cases,j,output[j],expected[j]);}++fail;}++cases;
    }
    std::printf("{\"cases\":%u,\"mismatches\":%u}\n",cases,fail);return fail?1:0;
}
#endif
