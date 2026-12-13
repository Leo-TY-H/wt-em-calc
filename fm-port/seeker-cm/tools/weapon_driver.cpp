#include "../countermeasure_weapon.h"
#include "../weapon_random.h"
alignas(8) static unsigned char input[160],output[64];
static unsigned u(unsigned n){unsigned v;__builtin_memcpy(&v,input+4+n,4);return v;}
static int i(unsigned n){return wt_sensor::signed_word(u(n));}
static float f(unsigned n){float v;__builtin_memcpy(&v,input+4+n,4);return v;}
template<class T> static void put(unsigned n,T v){__builtin_memcpy(output+n,&v,4);}
struct Services {
    void event(unsigned id){unsigned n,code;__builtin_memcpy(&n,output+4,4);__builtin_memcpy(&code,output+8,4);put(4,n+1);put(8,(code<<4)|id);}
    float unit_reload_multiplier(int channel){event(1);put(12,channel);return f(32);}
    float tick_interval(){event(2);return f(36);}
    float entity_reload_multiplier(unsigned entity,unsigned weapon,unsigned group){event(3);put(16,entity);put(20,weapon);put(24,group);return f(40);}
};
extern "C" unsigned char* test_input(){return input;}
extern "C" unsigned char* test_output(){return output;}
extern "C" void test_evaluate(){
    __builtin_memset(output,0,64);unsigned kind;__builtin_memcpy(&kind,input,4);
    if(kind==1){
        float intervals[10];for(unsigned n=0;n<10;++n)intervals[n]=f(116+n*4);
        wt_sensor::WeaponTiming p{};
        p.now=f(0);p.caller_scale=f(4);p.gun_interval=f(8);p.random_k=f(16);
        p.reload_time=f(20);p.jammed_reload_time=f(24);p.change_type_reload_time=f(28);
        p.owner_present=u(44)!=0;p.owner_flags94=u(48);p.unit_id=u(52);p.weapon_index=u(56);p.entity_id=u(60);
        p.native_class_matches=u(64)!=0;p.selected_group=u(68);p.sequence=static_cast<unsigned short>(u(72));p.pattern_count=u(76);
        p.allow_unit_reload_mult=static_cast<unsigned char>(u(80));p.tick_object_present=u(84)!=0;p.flag705=static_cast<unsigned char>(u(88));
        p.arg_reload=static_cast<unsigned char>(u(92));p.arg_change=static_cast<unsigned char>(u(96));
        p.crew_channel=u(100) && i(104)>=0 && u(104)<u(108)?static_cast<short>(i(112)):-1;
        p.ammunition_intervals=intervals;Services services;put(0,wt_sensor::weapon_shot_interval(p,services));
    }else if(kind==2){
        wt_sensor::InventoryGroup groups[4]{};for(unsigned n=0;n<4;++n)groups[n].remaining=i(48+n*4);
        wt_sensor::InventoryGun gun{};gun.damaged=u(0)!=0;gun.flag_1a=u(4);gun.flag_1b=u(8);gun.owner_flags90=u(12);gun.owner_flags94=u(16);
        gun.owner_field3258=i(20);gun.owner_optional_present=u(24)!=0;gun.owner_optional_flag80=u(28)!=0;gun.synchronized_count=static_cast<short>(i(32));
        gun.group_count=u(36);gun.groups=groups;put(0,wt_sensor::weapon_available_rounds(gun,u(40),u(44)!=0));
    }else if(kind==3){
        wt_sensor::WeaponShotSequence state{f(16),f(20),static_cast<unsigned short>(u(8)),static_cast<signed char>(i(12))};
        wt_sensor::complete_weapon_shot(state,f(0),u(4));put(0,state.field500);put(4,state.field650);put(8,unsigned(state.sequence));put(12,int(state.requests));
    }else if(kind==4){
        wt_sensor::WeaponGroupConsumption group{i(0),i(4),i(8),i(12),i(16),static_cast<unsigned char>(u(20))};
        bool owner=(u(32)&0x100)?(u(36)&0x8001)==0x8001 && i(40)!=0:!u(44) || u(48);
        int result=wt_sensor::consume_weapon_group(group,i(24),u(28)!=0,owner);
        put(0,group.remaining);put(4,unsigned(group.cartridge_flag98));put(8,result);
    }else if(kind==5){
        auto result=wt_sensor::aircraft_weapon_random(f(0),f(4),u(8),u(12),f(16));
        put(0,result.seed);put(4,result.gate_sample);put(8,unsigned(result.gate));
    }
}
#if !defined(__wasm__)
#include <cstdio>
#include <cstring>
int main(int argc,char** argv){
    if(argc!=3)return 2;
    auto a=std::fopen(argv[1],"rb"),b=std::fopen(argv[2],"rb");if(!a || !b)return 2;
    unsigned count=0,fail=0;unsigned char expected[64];size_t bytes;
    while((bytes=std::fread(input,1,160,a))!=0){
        if(bytes!=160 || std::fread(expected,1,64,b)!=64)return 3;
        test_evaluate();if(std::memcmp(output,expected,64)){if(fail<8)std::printf("mismatch %u\n",count);++fail;}++count;
    }
    if(std::ferror(a) || std::fgetc(b)!=EOF || std::ferror(b))return 3;
    std::fclose(a);std::fclose(b);std::printf("cases=%u failures=%u\n",count,fail);return fail?1:0;
}
#endif
