#include "../cm_lifecycle_grid.h"
using namespace wt_sensor;
alignas(16) static unsigned char input[1032],output[8368];
extern "C" unsigned char* test_input(){return input;}
extern "C" unsigned char* test_output(){return output;}
static unsigned word(unsigned p){unsigned v;__builtin_memcpy(&v,input+p,4);return v;}
static float real(unsigned p){float v;__builtin_memcpy(&v,input+p,4);return v;}
struct Storage {
 CmGridBinding* bindings;bool fail_shrink;
 bool reserve(CmSpatialGrid&,unsigned wanted){return wanted<=64;}
 bool shrink(CmSpatialGrid&,unsigned){return !fail_shrink;}
 void reindex(unsigned long long actor,unsigned index){bindings[actor-1].index=index;}
 void unbind(unsigned long long actor){bindings[actor-1].grid=nullptr;bindings[actor-1].index=0;}
};
extern "C" void test_evaluate(){
 __builtin_memset(output,0,sizeof(output));CmSpatialNode nodes[2][64]{},scratch[64]{};CmSpatialCell cells[2][256]{};CmSpatialGrid grids[2]{};CmGridBinding bindings[16]{};
 for(unsigned g=0;g<2;++g)cm_grid_initialize_projectiles(grids[g],nodes[g],cells[g]);
 for(unsigned a=0;a<16;++a)bindings[a].actor_key=a+1;
 Storage storage{bindings,bool(word(4))};unsigned status=0,count=word(0);if(count>32){status=1;count=0;}
 for(unsigned i=0;i<count && !status;++i){unsigned at=8+i*32,op=word(at),actor=word(at+4),g=word(at+8);float xyz[3]={real(at+12),real(at+16),real(at+20)};
  if(actor>=16 || g>=2){status=2;break;}bool ok=false;
  if(op==0)ok=cm_grid_bind(bindings[actor],grids+g,xyz,real(at+24),storage);
  else if(op==1)ok=cm_grid_bind(bindings[actor],nullptr,xyz,real(at+24),storage);
  else if(op==2)ok=cm_grid_compact(grids[g],scratch,64,storage);
  else if(op==3)ok=cm_grid_update_actor(bindings[actor],word(at+28),xyz,real(at+24));
  else if(op==4)ok=cm_grid_reset(grids[g],storage);
  if(!ok)status=3;
 }
 __builtin_memcpy(output,&status,4);unsigned at=16;
 for(unsigned g=0;g<2;++g){auto& grid=grids[g];__builtin_memcpy(output+at,&grid.node_count,4);__builtin_memcpy(output+at+4,&grid.node_capacity,4);__builtin_memcpy(output+at+8,&grid.max_radius,4);at+=16;
  __builtin_memcpy(output+at,cells[g],2048);at+=2048;__builtin_memcpy(output+at,nodes[g],grid.node_count*32);at+=2048;
 }
 for(unsigned a=0;a<16;++a){unsigned g=bindings[a].grid?unsigned(bindings[a].grid-grids)+1:0;__builtin_memcpy(output+at,&g,4);__builtin_memcpy(output+at+4,&bindings[a].index,4);at+=8;}
}
#ifndef __wasm__
#include <cstdio>
int main(int argc,char**argv){if(argc!=3)return 2;FILE*f=fopen(argv[1],"rb"),*e=fopen(argv[2],"rb");if(!f||!e)return 2;unsigned n=0,fail=0;unsigned char expected[sizeof(output)];while(fread(input,sizeof(input),1,f)==1){if(fread(expected,sizeof(expected),1,e)!=1)return 2;test_evaluate();for(unsigned j=0;j<sizeof(output);++j)if(output[j]!=expected[j]){if(fail<8)printf("case=%u offset=%u actual=%02x expected=%02x\n",n,j,output[j],expected[j]);++fail;break;}++n;}printf("cases=%u mismatches=%u\n",n,fail);return fail?1:0;}
#endif
