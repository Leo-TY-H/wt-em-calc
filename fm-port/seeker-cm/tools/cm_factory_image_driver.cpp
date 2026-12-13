#include "../cm_factory_image.h"
#include "../cm_factory_bind.h"
using namespace wt_sensor;
alignas(16) static unsigned char input[96],output[2176];
extern "C" unsigned char* test_input(){return input;}extern "C" unsigned char* test_output(){return output;}
struct BindingServices {
 unsigned char props[0xa60]{},geometry[104]{};CmBoundRocketProperties bound{};bool unexpected=false;
 BindingServices(){
  cm_image_store(props,0xc,2u);cm_image_store(props,0x110,300.f);cm_image_store(props,0x2a0,cm_image_load<float>(input,60));cm_image_store(props,0x9f0,0xffffffffu);cm_image_store(props,0x670,1u);cm_image_store(props,0x678,input[58]?1.f:0.f);
  for(unsigned j=0;j<26;++j)cm_image_store(geometry,j*4,cm_image_load<float>(input,64)+float(j)*.125f);
  bound={0x220058000ull,{props,sizeof(props),nullptr,0}};
 }
 bool rocket_properties_147bac950(unsigned id,const CmBoundRocketProperties*& out){if(id!=1){unexpected=true;return false;}out=&bound;return true;}
 bool resource_147bbd4e8(unsigned id,const CmResetResource*& out){if(id!=2)unexpected=true;out=nullptr;return true;}
 bool geometry_resource(unsigned id,CmSetupGeometry& out){if(id!=2)unexpected=true;out={geometry,nullptr,0};return true;}
 bool copy_geometry_rows(unsigned char* body,const unsigned char*,unsigned count){if(count)unexpected=true;cm_image_store(body,0x1c0,count);return true;}
 void bind_effect_141ba90f0(unsigned long long h,unsigned long long p,float t){if(h!=0x220024000ull || p!=bound.key+0x8b8 || t!=300.f)unexpected=true;}
 void detach_1440541d0(unsigned long long,unsigned char*){unexpected=true;}
 void destroy_1435799e0(unsigned long long){unexpected=true;}void free_146c07c8c(unsigned long long){unexpected=true;}
 void destroy_attached_slot0(unsigned long long,unsigned){unexpected=true;}
 bool model(unsigned long long,CmResetModel&){unexpected=true;return false;}
 void allocator_free_slot40(unsigned long long){unexpected=true;}void destroy_model_1436fdbf0(unsigned long long){unexpected=true;}void destroy_model_1436f90e0(unsigned long long){unexpected=true;}
 bool clone_model_14058f9d0(unsigned long long,unsigned,unsigned,CmResetModel&){unexpected=true;return false;}
 bool resource_auxiliary_14141e660(unsigned char*,unsigned){unexpected=true;return false;}
 void helper_entry_141c68380(unsigned long long,unsigned long long){unexpected=true;}
};
extern "C" void test_evaluate(){
 CmFreshRocketGlobals g{};__builtin_memcpy(&g.object_key,input,8);__builtin_memcpy(&g.allocator_a,input+8,8);__builtin_memcpy(&g.allocator_b,input+16,8);__builtin_memcpy(&g.helper_a_key,input+24,8);__builtin_memcpy(&g.helper_b_key,input+32,8);__builtin_memcpy(&g.reference_epoch,input+40,4);unsigned seed;__builtin_memcpy(&seed,input+44,4);__builtin_memcpy(&g.atmosphere_cap,input+48,4);__builtin_memcpy(&g.density,input+52,4);g.helper_b_padding53=input[56];
 CmFreshRocketImage image;cm_construct_fresh_rocket(g,seed,image);unsigned property=1;
 if(input[57]){BindingServices services;CmResetWorld world{g.reference_epoch,g.atmosphere_cap,g.density};if(cm_bind_rocket_properties(image.body,1,world,seed,services)!=CmBindStatus::ok || services.unexpected)property=0xbadbad00;}
 __builtin_memcpy(output,image.body,0x808);__builtin_memcpy(output+0x808,image.helper_a,0x18);__builtin_memcpy(output+0x820,image.helper_b,0x58);__builtin_memcpy(output+2168,&seed,4);__builtin_memcpy(output+2172,&property,4);
}
#ifndef __wasm__
#include <cstdio>
int main(int argc,char**argv){if(argc!=3)return 2;FILE*f=fopen(argv[1],"rb"),*e=fopen(argv[2],"rb");if(!f||!e)return 2;unsigned n=0,fail=0;unsigned char expected[2176];while(fread(input,96,1,f)==1){if(fread(expected,2176,1,e)!=1)return 2;test_evaluate();for(unsigned j=0;j<2176;++j)if(output[j]!=expected[j]){if(fail<8)printf("case=%u offset=%u actual=%02x expected=%02x\n",n,j,output[j],expected[j]);++fail;break;}++n;}printf("cases=%u mismatches=%u\n",n,fail);return fail?1:0;}
#endif
