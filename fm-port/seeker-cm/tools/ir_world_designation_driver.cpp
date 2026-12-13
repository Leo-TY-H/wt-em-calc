#include "../ir_world_designation.h"
using namespace wt_sensor;
alignas(16) static unsigned char input[616],output[140];
static unsigned word(unsigned o){return ir_nav_word(input,o);}static float scalar(unsigned o){return ir_nav_float(input,o);}
extern "C" unsigned char* test_input(){return input;}extern "C" unsigned char* test_output(){return output;}
extern "C" void test_evaluate(){
    float body[14],values[18];IrWorldDesignation records[4];IrWorldAim aim;IrInertialState state;
    __builtin_memcpy(body,input,56);__builtin_memcpy(records,input+56,320);__builtin_memcpy(&aim,input+392,92);__builtin_memcpy(&state,input+484,44);__builtin_memcpy(values,input+528,72);
    IrWorldAimServices services{nullptr,nullptr,true,scalar(388)};
    unsigned status=word(376)>4?2:ir_world_select_aim(body,records,word(376),word(380),word(384),aim,services);
    IrInertialDesignation q{values,values+3,values+6,values+9,values+12,values+15,bool(word(600)&1),bool(word(600)&2),bool(word(600)&4),scalar(604),scalar(608),static_cast<unsigned char>(word(612))};
    ir_inertial_designate(state,q);__builtin_memcpy(output,&aim,92);__builtin_memcpy(output+92,&state,44);__builtin_memcpy(output+136,&status,4);
}
#if !defined(__wasm__)
#include <cstdio>
#include <cstring>
int main(int argc,char** argv){if(argc!=3)return 2;auto a=std::fopen(argv[1],"rb"),b=std::fopen(argv[2],"rb");if(!a||!b)return 2;unsigned count=0,failures=0;unsigned char expected[140];size_t got;
    while((got=std::fread(input,1,sizeof(input),a))!=0){if(got!=sizeof(input)||std::fread(expected,1,sizeof(expected),b)!=sizeof(expected))return 3;test_evaluate();if(std::memcmp(output,expected,sizeof(output))){if(failures<8){std::printf("mismatch %u",count);for(unsigned j=0;j<140;++j)if(output[j]!=expected[j])std::printf(" %u:%02x/%02x",j,output[j],expected[j]);std::puts("");}++failures;}++count;}
    if(std::ferror(a)||std::fgetc(b)!=EOF||std::ferror(b))return 3;std::printf("cases=%u failures=%u\n",count,failures);return failures?1:0;}
#endif
