#include "../aircraft_signature.h"
using namespace wt_sensor;
alignas(8) static unsigned char input[880],output[64];
static unsigned word(unsigned off){unsigned v;__builtin_memcpy(&v,input+off,4);return v;}
static float scalar(unsigned off){float v;__builtin_memcpy(&v,input+off,4);return v;}
static double wide(unsigned off){double v;__builtin_memcpy(&v,input+off,8);return v;}
extern "C" unsigned char* test_input(){return input;}
extern "C" unsigned char* test_output(){return output;}
extern "C" unsigned test_evaluate(){
    AircraftSignatureQuery q;static_assert(sizeof(q)==140,"fixture query");__builtin_memcpy(&q,input,140);
    AircraftEngine engines[4]{};float nozzles[4][3][3];
    for(unsigned i=0;i<4;++i){unsigned a=328+i*136;auto& e=engines[i];
        e.properties={word(a),scalar(a+4),scalar(a+8),scalar(a+12),scalar(a+16),scalar(a+20),word(a+24),static_cast<unsigned char>(word(a+28))};
        e.omega=scalar(a+32);e.afterburner=word(a+36)!=0;e.nozzle_flag=static_cast<unsigned char>(word(a+40));e.nozzle_count=word(a+44);
        __builtin_memcpy(e.position,input+a+48,12);__builtin_memcpy(e.axis,input+a+60,12);__builtin_memcpy(nozzles[i],input+a+72,36);e.nozzles=nozzles[i];
        for(unsigned j=0;j<4;++j)e.turbine.bases[j]=scalar(a+108+j*4);e.turbine.maximum_afterburner=scalar(a+124);e.turbine.maximum_omega=scalar(a+128);
    }
    AircraftSignatureState state{scalar(140),scalar(144),{static_cast<unsigned char>(word(188)),wide(152),wide(160),scalar(168),scalar(172),scalar(176)},engines,word(180),word(184)};
    ThermalRow rows[4];__builtin_memcpy(rows,input+280,48);
    AircraftSignatureGlobals g{word(192),word(196),word(200),word(204),word(208),word(212),word(216),word(220),
        scalar(224),scalar(228),scalar(232),scalar(236),scalar(240),scalar(244),{scalar(248),scalar(252),scalar(256)},scalar(260),scalar(264),scalar(268),rows,word(272),word(276)!=0};
    AircraftSignatureRecord result;__builtin_memset(&result,0xa5,sizeof(result));unsigned status=unsigned(aircraft_signature(state,g,q,result));
    __builtin_memcpy(output,&status,4);__builtin_memcpy(output+4,&result,60);return 0;
}
#ifndef __wasm__
#include <cstdio>
#include <cstring>
int main(int argc,char** argv){
    if(argc!=3)return 2;FILE* f=std::fopen(argv[1],"rb");FILE* e=std::fopen(argv[2],"rb");if(!f||!e)return 2;
    unsigned cases=0,fail=0;unsigned char expected[64];
    while(std::fread(input,1,sizeof(input),f)==sizeof(input)){
        if(std::fread(expected,1,sizeof(expected),e)!=sizeof(expected))return 2;test_evaluate();
        if(std::memcmp(output,expected,sizeof(output))){if(fail<8){unsigned j=0;while(output[j]==expected[j])++j;std::fprintf(stderr,"case %u byte %u got %02x expected %02x\n",cases,j,output[j],expected[j]);}++fail;}++cases;
    }
    std::printf("{\"cases\":%u,\"mismatches\":%u}\n",cases,fail);return fail?1:0;
}
#endif
