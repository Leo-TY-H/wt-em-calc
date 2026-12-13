#include "../countermeasure_inventory.h"
using namespace wt_sensor;
alignas(8) static unsigned char input[652],output[12];
static unsigned word(unsigned off){unsigned v;__builtin_memcpy(&v,input+off,4);return v;}
static float scalar(unsigned off){float v;__builtin_memcpy(&v,input+off,4);return v;}
extern "C" unsigned char* test_input(){return input;}
extern "C" unsigned char* test_output(){return output;}
extern "C" unsigned test_evaluate(){
    InventoryGroup groups[4][4];InventoryGun guns[4];
    for(unsigned i=0;i<4;++i){unsigned at=4+i*160;
        guns[i]={word(at)!=0,word(at+4)!=0,word(at+8)!=0,static_cast<unsigned char>(word(at+12)),static_cast<unsigned char>(word(at+16)),word(at+20),word(at+24),word(at+28)!=0,word(at+32)!=0,signed_word(word(at+36)),static_cast<short>(signed_word(word(at+40))),word(at+44),groups[i]};
        for(unsigned j=0;j<4;++j){unsigned g=at+48+j*28;groups[i][j]={signed_word(word(g)),signed_word(word(g+4)),signed_word(word(g+8)),{word(g+12)!=0,static_cast<unsigned char>(word(g+16)),scalar(g+20)}};}
    }
    auto result=countermeasure_counts(guns,word(0));int mode=signed_word(word(644));set_countermeasure_mode(signed_word(word(648)),mode);
    __builtin_memcpy(output,&result,8);__builtin_memcpy(output+8,&mode,4);return 0;
}
#ifndef __wasm__
#include <cstdio>
#include <cstring>
int main(int argc,char** argv){
    if(argc!=3)return 2;FILE* f=std::fopen(argv[1],"rb");FILE* e=std::fopen(argv[2],"rb");if(!f||!e)return 2;
    unsigned cases=0,fail=0;unsigned char expected[12];
    while(std::fread(input,1,sizeof(input),f)==sizeof(input)){
        if(std::fread(expected,1,sizeof(expected),e)!=sizeof(expected))return 2;test_evaluate();
        if(std::memcmp(output,expected,sizeof(output))){if(fail<8){unsigned j=0;while(output[j]==expected[j])++j;std::fprintf(stderr,"case %u byte %u got %02x expected %02x\n",cases,j,output[j],expected[j]);}++fail;}++cases;
    }
    std::printf("{\"cases\":%u,\"mismatches\":%u}\n",cases,fail);return fail?1:0;
}
#endif
