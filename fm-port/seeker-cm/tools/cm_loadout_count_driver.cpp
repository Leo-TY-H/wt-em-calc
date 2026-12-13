#include "../cm_loadout_count.h"
using namespace wt_sensor;
alignas(16) static unsigned char input[36],output[16];
extern "C" unsigned char* test_input(){return input;}
extern "C" unsigned char* test_output(){return output;}
extern "C" void test_evaluate(){
 CmLoadoutCountInput p{};__builtin_memcpy(&p,input,36);
 CmLoadoutCountOutput result{};unsigned status=cm_loadout_count(p,result)?0:2;
 __builtin_memcpy(output,&status,4);__builtin_memcpy(output+4,&result,12);
}
static_assert(sizeof(CmLoadoutCountInput)==36,"count wire");
#ifndef __wasm__
#include <cstdio>
int main(int argc,char**argv){if(argc!=3)return 2;FILE*f=fopen(argv[1],"rb"),*e=fopen(argv[2],"rb");if(!f||!e)return 2;unsigned n=0,fail=0;unsigned char expected[16];while(fread(input,36,1,f)==1){if(fread(expected,16,1,e)!=1)return 2;test_evaluate();for(unsigned j=0;j<16;++j)if(output[j]!=expected[j]){if(fail<8)printf("case=%u offset=%u actual=%02x expected=%02x\n",n,j,output[j],expected[j]);++fail;break;}++n;}printf("cases=%u mismatches=%u\n",n,fail);return fail?1:0;}
#endif
