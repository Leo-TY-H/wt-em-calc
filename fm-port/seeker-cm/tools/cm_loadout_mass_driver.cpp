#include "../cm_loadout_mass.h"
using namespace wt_sensor;
alignas(16) static unsigned char input[96],output[24];
extern "C" unsigned char* test_input(){return input;}extern "C" unsigned char* test_output(){return output;}
static unsigned word(unsigned p){unsigned v;__builtin_memcpy(&v,input+p,4);return v;}static int integer(unsigned p){int v;__builtin_memcpy(&v,input+p,4);return v;}static float real(unsigned p){float v;__builtin_memcpy(&v,input+p,4);return v;}
extern "C" void test_evaluate(){CmWeaponMassInputs p{};p.dropped2c2=word(0);p.external4c8=word(4);p.dynamic_count5b9=word(8);p.synchronized2c0=static_cast<short>(integer(12));p.configured9c=integer(16);p.first_ammunition_present=word(20)&1;p.first_ammunition_resource_ready=word(20)&2;p.ammunition_mass4=real(24);p.launcher_mass4a8=real(28);p.drag_cx4b8=real(32);__builtin_memcpy(p.cm_offset4ac,input+36,12);__builtin_memcpy(p.gun_frame98,input+48,48);CmWeaponMassResult result{};unsigned status=cm_weapon_mass(p,result)?0:2;float drag=cm_weapon_external_drag(p);__builtin_memcpy(output,&status,4);__builtin_memcpy(output+4,&result,16);__builtin_memcpy(output+20,&drag,4);}
#ifndef __wasm__
#include <cstdio>
int main(int argc,char**argv){if(argc!=3)return 2;FILE*f=fopen(argv[1],"rb"),*e=fopen(argv[2],"rb");if(!f||!e)return 2;unsigned n=0,fail=0;unsigned char expected[24];while(fread(input,96,1,f)==1){if(fread(expected,24,1,e)!=1)return 2;test_evaluate();for(unsigned j=0;j<24;++j)if(output[j]!=expected[j]){if(fail<8)printf("case=%u offset=%u actual=%02x expected=%02x\n",n,j,output[j],expected[j]);++fail;break;}++n;}printf("cases=%u mismatches=%u\n",n,fail);return fail?1:0;}
#endif
