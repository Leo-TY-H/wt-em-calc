#include "../cm_controller_select.h"
using namespace wt_sensor;
alignas(16) static unsigned char input[1088],output[2048];
extern "C" unsigned char* test_input(){return input;}extern "C" unsigned char* test_output(){return output;}
static unsigned word(unsigned at){unsigned x;__builtin_memcpy(&x,input+at,4);return x;}static int integer(unsigned at){int x;__builtin_memcpy(&x,input+at,4);return x;}static float real(unsigned at){float x;__builtin_memcpy(&x,input+at,4);return x;}
struct Services {
 WeaponRequestQueue queues[8]{};CmSelectorEntry entries[64]{};unsigned events=0;bool failed=false;
 void event(unsigned kind,unsigned gun=0,unsigned arg=0){if(events>=448){failed=true;return;}unsigned value=(kind<<24)|((gun&255)<<16)|(arg&65535);__builtin_memcpy(output+256+events*4,&value,4);++events;}
 bool owner_pose_slot88(){event(4);return true;}
 bool damage_14144d6d0(CmSelectorGun& gun,bool& value){value=gun.inventory.damaged;event(1,unsigned(gun.key)-1,value);return true;}
 bool reserve_selection(CmSelectorBuffer& b,unsigned n){event(2,0,n);if(n>64)return false;b.entries=entries;b.storage_capacity=64;return true;}
 void release_selection(CmSelectorBuffer&){event(3);}
 bool set_count_slot_e0(CmSelectorGun& gun,unsigned count){event(7,unsigned(gun.key)-1,count);return true;}
 bool category_counter_141489850(unsigned){failed=true;return false;}
 bool fm_fire_143270c90(){failed=true;return false;}
 bool admit_slot120(CmSelectorGun& gun,int n,float delay,float delta,float now,bool force){
  if(delay!=0.f || delta!=real(32) || now!=real(36) || force)failed=true;
  event(5,unsigned(gun.key)-1,(unsigned(n)&255)|((gun.selected62c&255)<<8));gun.pending528=static_cast<unsigned char>(n);return true;
 }
 bool queue_1413e13d0(CmSelectorGun& gun,const unsigned char* groups,unsigned n,float delay,float delta,float now,bool force){
  unsigned packed=n;for(unsigned j=0;j<n;++j)packed|=unsigned(groups[j])<<(4+2*j);event(6,unsigned(gun.key)-1,packed);
  auto& q=queues[gun.key-1];q.selected=static_cast<unsigned char>(gun.selected62c);q.pending=gun.pending528;
  auto admission=[&](WeaponRequestQueue& queue,unsigned count){gun.selected62c=queue.selected;admit_slot120(gun,int(count),delay,delta,now,force);queue.pending=gun.pending528;};
  bool ok=queue_weapon_request(q,groups,n,admission);gun.selected62c=q.selected;gun.pending528=q.pending;return ok;
 }
 void no_launchers_1419bb2a0(unsigned,unsigned,unsigned){failed=true;}
 bool selection_event_1430cbd30(){failed=true;return false;}
 bool warning_after_attempt(CmSelectorGun*const*,unsigned,int){failed=true;return false;}
};
extern "C" void test_evaluate(){
 __builtin_memset(output,0,sizeof(output));CmSelectorGun guns[8]{};CmSelectorGun* pointers[8]{};InventoryGroup groups[8][4]{};short pylons[8]{};Services services;unsigned count=word(0);if(count>8){output[12]=1;return;}
 for(unsigned i=0;i<8;++i){unsigned at=64+i*128;auto& g=guns[i];g.key=i+1;g.vtable_key=0x146da8458ull;g.kind14=14;g.inventory.present=word(at)!=0;g.inventory.native_class_matches=true;g.inventory.group_count=word(at+4);g.inventory.groups=groups[i];g.selected62c=word(at+8);g.pending528=word(at+12);g.inventory.flag_1a=word(at+16);g.inventory.flag_1b=word(at+20);g.inventory.synchronized_count=static_cast<short>(integer(at+24));unsigned flags=word(at+28);g.external4c8=flags&1;g.separate4c9=(flags>>1)&1;g.realistic4ca=(flags>>2)&1;g.inventory.damaged=flags&8;g.salvo4cc=integer(at+32);g.field298=real(at+36);g.field29c=real(at+40);g.block2e2=word(at+44);g.mask2e4=word(at+48);g.pylon2a4=static_cast<short>(integer(at+52));g.pylon_table_present=word(at+56)&1;g.pylon_count=1;pylons[i]=(word(at+56)&2)?0:1;g.pylon_first_types=pylons+i;
  unsigned owner=word(at+60);g.inventory.owner_optional_present=owner&1;g.inventory.owner_optional_flag80=owner&2;g.inventory.owner_flags90=(owner&4)?0x100:0;g.inventory.owner_flags94=(owner&8)?0x8001:0;g.inventory.owner_field3258=(owner&16)?1:0;
  for(unsigned j=0;j<4;++j){groups[i][j].remaining=integer(at+64+j*12);groups[i][j].flare_weight=integer(at+68+j*12);groups[i][j].chaff_weight=integer(at+72+j*12);}
  for(auto& value:services.queues[i].storage)value=0xa5;pointers[i]=g.inventory.present?&g:nullptr;
 }
 unsigned flags=word(16);CmSelectorWorld world{bool(flags&2),static_cast<unsigned char>(flags&1),static_cast<unsigned char>(word(20)),static_cast<unsigned char>((flags>>4)&1),static_cast<unsigned char>((flags>>3)&1),static_cast<unsigned char>((flags>>2)&1),real(24),false};
 CmSelectorInputs request{word(4),word(8),static_cast<unsigned char>(word(12)),bool(word(40)),real(32),real(36)};unsigned char indices[6]{};CmSelectorBuffer buffer{nullptr,0,0,0,indices,6};
 bool success=cm_select_countermeasures(pointers,count,request,world,buffer,services);unsigned status=(!success || services.failed)?2:0;__builtin_memcpy(output,&services.events,4);__builtin_memcpy(output+12,&status,4);
 for(unsigned i=0;i<8;++i){unsigned at=16+i*24,values[3]={guns[i].pending528,guns[i].selected62c,services.queues[i].count};__builtin_memcpy(output+at,values,12);__builtin_memcpy(output+at+12,services.queues[i].storage,6);}
}
#ifndef __wasm__
#include <cstdio>
int main(int argc,char**argv){if(argc!=3)return 2;FILE*f=fopen(argv[1],"rb"),*e=fopen(argv[2],"rb");if(!f||!e)return 2;unsigned n=0,fail=0;unsigned char expected[2048];while(fread(input,1088,1,f)==1){if(fread(expected,2048,1,e)!=1)return 2;test_evaluate();for(unsigned j=0;j<2048;++j)if(output[j]!=expected[j]){if(fail<8)printf("case=%u offset=%u actual=%02x expected=%02x\n",n,j,output[j],expected[j]);++fail;break;}++n;}printf("cases=%u mismatches=%u\n",n,fail);return fail?1:0;}
#endif
