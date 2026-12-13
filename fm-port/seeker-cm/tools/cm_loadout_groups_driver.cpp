#include "../cm_loadout_groups.h"
using namespace wt_sensor;
alignas(16) static unsigned char input[768],output[160];
extern "C" unsigned char* test_input(){return input;}extern "C" unsigned char* test_output(){return output;}
static unsigned word(unsigned p){unsigned v;__builtin_memcpy(&v,input+p,4);return v;}static int integer(unsigned p){int v;__builtin_memcpy(&v,input+p,4);return v;}
static const char* mods[8]={"mod0","mod1","mod2","mod3","mod4","mod5","mod6","mod7"};
static const char* ammo[4]={"ammo0","ammo1","ammo2","ammo3"};
static const char* assets[8]={"weapon0","weapon1","weapon2","weapon3","weapon4","weapon5","weapon6","weapon7"};
static const char* text(int code){return code<0?nullptr:code==0?"":ammo[unsigned(code-1)&3];}
struct Services {
 CmLoadoutModificationNode vehicle[8]{},global[8]{};CmLoadoutWeaponDefinition definitions[8]{};
 const char* children[8][4]{};unsigned count=0;bool present[8]{},failed=false;unsigned char policy=1;
 bool resolve_modification_1410abe00(const char* name,const CmLoadoutModification*& out,bool& resolved){resolved=cm_resolve_modification_effects(name,vehicle,count,global,count,out);return true;}
 bool weapon_definition_140ec7ab0(const char* name,unsigned char requested,const CmLoadoutWeaponDefinition*& out){if(requested!=policy)failed=true;for(unsigned j=0;j<8;++j)if(cm_loadout_name_equal(name,assets[j])){out=present[j]?definitions+j:nullptr;return true;}failed=true;return false;}
 void release_weapon_definition(const CmLoadoutWeaponDefinition*){}
};
extern "C" void test_evaluate(){
 __builtin_memset(output,0,sizeof(output));Services services;unsigned count=word(0),weapons_count=word(4),flags=word(8);if(count>8 || weapons_count>8){output[0]=2;return;}services.count=count;
 for(unsigned j=0;j<8;++j){unsigned at=32+j*32;services.vehicle[j]={mods[j],bool(word(at)&1),{text(integer(at+4)),text(integer(at+8))}};services.global[j]={mods[j],bool(word(at)&2),{text(integer(at+12)),text(integer(at+16))}};}
 CmLoadoutWeaponNode weapons[8]{};const char* kinds[3]={"Weapon","weapon","other"};
 for(unsigned j=0;j<8;++j){unsigned at=288+j*48,bits=word(at+4);weapons[j]={kinds[word(at)%3],bool(bits&1),integer(at+8),assets[j],integer(at+12),bool(bits&8),integer(at+16)};services.present[j]=bits&2;auto& d=services.definitions[j];d.is_bullet_belt=(bits&4)||(bits&16);d.cartridge=(bits&32)?1:integer(at+20);d.child_names=services.children[j];d.child_count=0;for(unsigned k=0;k<4;++k)if(word(at+24)&(1u<<k))services.children[j][d.child_count++]=ammo[k];}
 CmLoadoutGroupWorld world{static_cast<unsigned char>(flags&1),bool(flags&2),static_cast<unsigned char>((flags>>2)&1)};services.policy=(!world.flag147bc86ed&&world.config_present)?static_cast<unsigned char>(world.flag2500^1):1;
 const char* scratch_mods[8]{},*unique[8]{};CmLoadoutGroupScratch scratch{scratch_mods,8,unique,8};CmLoadoutGroupRow rows[8]{};
 unsigned status=cm_loadout_group_rows(mods,count,weapons,weapons_count,world,rows,8,scratch,services)&&!services.failed?0:2;
 __builtin_memcpy(output,&status,4);__builtin_memcpy(output+4,&weapons_count,4);
 for(unsigned j=0;j<weapons_count;++j){unsigned name=0;for(unsigned k=0;k<4;++k)if(cm_loadout_name_equal(rows[j].modification,ammo[k]))name=k+1;unsigned at=16+j*16;__builtin_memcpy(output+at,&name,4);__builtin_memcpy(output+at+4,&rows[j].cartridges,4);__builtin_memcpy(output+at+8,&rows[j].common_divisor,4);__builtin_memcpy(output+at+12,&rows[j].ratio,4);}
}
#ifndef __wasm__
#include <cstdio>
int main(int argc,char**argv){if(argc!=3)return 2;FILE*f=fopen(argv[1],"rb"),*e=fopen(argv[2],"rb");if(!f||!e)return 2;unsigned n=0,fail=0;unsigned char expected[160];while(fread(input,768,1,f)==1){if(fread(expected,160,1,e)!=1)return 2;test_evaluate();for(unsigned j=0;j<160;++j)if(output[j]!=expected[j]){if(fail<8)printf("case=%u offset=%u actual=%02x expected=%02x\n",n,j,output[j],expected[j]);++fail;break;}++n;}printf("cases=%u mismatches=%u\n",n,fail);return fail?1:0;}
#endif
