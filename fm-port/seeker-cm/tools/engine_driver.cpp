#include "../engine_emission.h"
using namespace wt_sensor;
alignas(8) static unsigned char input[560],output[48];
static unsigned word(unsigned off){unsigned v;__builtin_memcpy(&v,input+off,4);return v;}
static float scalar(unsigned off){float v;__builtin_memcpy(&v,input+off,4);return v;}
static double wide(unsigned off){double v;__builtin_memcpy(&v,input+off,8);return v;}
extern "C" unsigned char* test_input(){return input;}
extern "C" unsigned char* test_output(){return output;}
extern "C" unsigned test_evaluate(){
    float density[4],speed[4],cells[16][4],values[4][5];TurbineMode modes[4];
    __builtin_memcpy(density,input+120,16);__builtin_memcpy(speed,input+136,16);
    __builtin_memcpy(cells,input+152,256);__builtin_memcpy(modes,input+408,48);__builtin_memcpy(values,input+456,80);
    TurbineSignature t{density,word(100),speed,word(104),cells,word(108),
        {scalar(76),scalar(80),scalar(84),scalar(88)},scalar(92),scalar(96),word(112)!=0,modes,word(116),values};
    EngineSignatureProperties p{word(0),scalar(4),scalar(8),scalar(12),scalar(16),scalar(20),word(24),static_cast<unsigned char>(word(28))};
    EngineSignatureEnvironment env{static_cast<unsigned char>(word(40)),wide(48),wide(56),scalar(64),scalar(68),scalar(72)};
    auto e=engine_emission(p,t,scalar(32),word(36)!=0,env);__builtin_memcpy(output,&e,12);
    unsigned ix[2]={word(552),word(556)};auto v=turbine_emission(t,scalar(536),scalar(540),scalar(544),scalar(548),ix);
    __builtin_memcpy(output+12,&v,12);__builtin_memcpy(output+40,ix,8);
    unsigned zero[2]={0,0};float table[4];emission_table(t,scalar(536),scalar(540),table,zero);__builtin_memcpy(output+24,table,16);return 0;
}
#ifndef __wasm__
#include <cstdio>
#include <cstring>
int main(int argc,char** argv){
    if(argc!=3)return 2;FILE* f=std::fopen(argv[1],"rb");FILE* e=std::fopen(argv[2],"rb");if(!f||!e)return 2;
    unsigned cases=0,fail=0;unsigned char expected[48];
    while(std::fread(input,1,sizeof(input),f)==sizeof(input)){
        if(std::fread(expected,1,sizeof(expected),e)!=sizeof(expected))return 2;test_evaluate();
        if(std::memcmp(output,expected,sizeof(output))){if(fail<8){unsigned j=0;while(output[j]==expected[j])++j;std::fprintf(stderr,"case %u byte %u got %02x expected %02x\n",cases,j,output[j],expected[j]);}++fail;}++cases;
    }
    std::printf("{\"cases\":%u,\"mismatches\":%u}\n",cases,fail);return fail?1:0;
}
#endif
