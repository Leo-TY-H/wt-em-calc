#include "../weapon_request.h"
alignas(8) static unsigned char input[256],output[128];
static unsigned u(unsigned n){unsigned v;__builtin_memcpy(&v,input+4*n,4);return v;}
static float f(unsigned n){float v;__builtin_memcpy(&v,input+4*n,4);return v;}
static int i(unsigned n){int v;__builtin_memcpy(&v,input+4*n,4);return v;}
static void put(unsigned n,unsigned v){__builtin_memcpy(output+4*n,&v,4);}
struct Services {
    unsigned events=0,damage_calls=0,predicate_calls=0,metric_calls=0;
    void event(unsigned char code){output[88+events++]=code;}
    bool damage(){event(1);return (u(46)>>(damage_calls++))&1;}
    bool owner_predicate(){event(2);return (u(47)>>(predicate_calls++))&1;}
    float metric1d0(){event(3);return f(44+metric_calls++);}
    void stop(){event(4);}void remove_all(){event(5);}void remove_one(){event(6);}
    void add(){event(7);}void charge_effects(){event(8);}
    void operator()(wt_sensor::WeaponRequestQueue& q,unsigned n){
        event(9);put(23,q.selected);put(24,n);put(25,q.pending);q.pending=u(4);
    }
};
extern "C" unsigned char* test_input(){return input;}
extern "C" unsigned char* test_output(){return output;}
extern "C" void test_evaluate(){
    __builtin_memset(output,0,128);Services service;
    if(u(0)==1){
        wt_sensor::WeaponRequestQueue q{};q.count=u(1);q.selected=u(2);q.pending=u(3);
        __builtin_memcpy(q.storage,input+20,6);
        bool ok=wt_sensor::queue_weapon_request(q,input+32,u(10),service);
        put(0,q.count);put(1,q.selected);put(2,q.pending);put(3,ok);__builtin_memcpy(output+16,q.storage,6);
    }else{
        wt_sensor::WeaponAdmissionState s{};
        unsigned char* fields[]={&s.enabled324,&s.disabled8cc,&s.flag706,&s.flag325,&s.flag328,&s.flag2e3,
          &s.flag329,&s.mask4d8,&s.group62d,&s.active52a,&s.pending528,&s.flag642,&s.flag2c3,
          &s.flag641,&s.flag705,&s.flag2e0,&s.flag720};
        for(unsigned n=0;n<17;++n)*fields[n]=u(n+1);
        s.deadline648=f(18);s.charge724=f(19);s.interval4dc=f(20);s.mode548=i(21);
        wt_sensor::WeaponAdmissionInputs p{};
        p.requested=i(22);p.group_remaining=i(23);p.synchronized_count=i(24);
        p.delay=f(25);p.delta=f(26);p.now=f(27);p.shooting_charge=f(28);
        p.owner_present=u(29)&1;p.obstruction_present=u(29)&2;p.list_present=u(29)&4;p.force=u(29)&8;
        p.obstruction=f(30);p.owner_flags94=u(31);p.belt1a=u(32);p.belt1b=u(33);
        p.owner_status58=u(34);p.owner_flag1542=u(35);p.owner_aux_present=u(36);p.owner_aux_flag80=u(37);
        p.owner_kind8c=u(38);p.owner_mode4458=u(39);p.owner_flag5418=u(40);p.owner_flag3dc8=u(41);
        p.world478=f(42);p.owner_cfc=f(43);
        wt_sensor::admit_weapon_request(s,p,service);
        for(unsigned n=0;n<17;++n)put(n,*fields[n]);
        __builtin_memcpy(output+68,&s.deadline648,4);__builtin_memcpy(output+72,&s.charge724,4);
        __builtin_memcpy(output+76,&s.interval4dc,4);__builtin_memcpy(output+80,&s.mode548,4);
    }
    put(21,service.events);
}
#if !defined(__wasm__)
#include <cstdio>
#include <cstring>
int main(int argc,char** argv){
    if(argc!=3)return 2;auto a=std::fopen(argv[1],"rb"),b=std::fopen(argv[2],"rb");if(!a||!b)return 2;
    unsigned n=0,failed=0;unsigned char expected[128];size_t got;
    while((got=std::fread(input,1,256,a))!=0){
        if(got!=256||std::fread(expected,1,128,b)!=128)return 3;test_evaluate();
        if(std::memcmp(expected,output,128)){if(failed<8)std::printf("mismatch %u\n",n);++failed;}++n;
    }
    if(std::ferror(a)||std::fgetc(b)!=EOF||std::ferror(b))return 3;
    std::fclose(a);std::fclose(b);std::printf("cases=%u failures=%u\n",n,failed);return failed?1:0;
}
#endif
