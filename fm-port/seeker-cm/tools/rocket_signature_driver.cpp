#include "../rocket_signature.h"
#include "../projectile_motor.h"
alignas(8) static unsigned char input[1472],output[84];
static unsigned word(unsigned n){unsigned v;__builtin_memcpy(&v,input+n,4);return v;}
static float number(unsigned n){float v;__builtin_memcpy(&v,input+n,4);return v;}
struct Services {
    unsigned events=0,count=0;
    wt_sensor::ProjectileMotor motors[4];float clocks[4];wt_sensor::ProjectileMotorResult motor{};
    void event(unsigned value){events=(events<<4)|value;++count;}
    wt_sensor::Result common(const unsigned char* p,const wt_sensor::Query& q,wt_sensor::Record& r){
        event(2);return wt_sensor::signature(p,q,r);
    }
    bool motor_force(float& value){
        event(3);bool ok=wt_sensor::projectile_motor(motors,word(36),clocks,motor);value=motor.force;return ok;
    }
    wt_sensor::Result motor_signature(const unsigned char* p,const wt_sensor::Query& q,wt_sensor::Record& r){
        event(1);return wt_sensor::rocket_motor_signature(p,q,word(20),number(24),r,*this);
    }
    wt_sensor::Result attached_signature(const wt_sensor::Query&,float,wt_sensor::Record& r){
        event(4);__builtin_memcpy(r.bytes,input+1412,60);return wt_sensor::ok;
    }
};
extern "C" unsigned char* test_input(){return input;}
extern "C" unsigned char* test_output(){return output;}
extern "C" void test_evaluate(){
    __builtin_memset(output,0,84);Services service;__builtin_memcpy(service.clocks,input+40,16);__builtin_memcpy(service.motors,input+56,416);
    wt_sensor::Result status=wt_sensor::ok;wt_sensor::Record record{};
    if(word(0)==0){float force;if(!service.motor_force(force))status=wt_sensor::invalid;}
    else{
        wt_sensor::Query query;__builtin_memcpy(&query,input+472,100);
        wt_sensor::RocketSignatureState state{number(8),number(12),number(16),input[28],input[29],input[30],input[31],input[32],input[33]!=0};
        status=wt_sensor::rocket_signature(input+572,query,number(4),state,record,service);
    }
    __builtin_memcpy(output,record.bytes,60);__builtin_memcpy(output+60,&service.motor,12);
    __builtin_memcpy(output+72,&service.events,4);__builtin_memcpy(output+76,&service.count,4);__builtin_memcpy(output+80,&status,4);
}
#if !defined(__wasm__)
#include <cstdio>
#include <cstring>
int main(int argc,char** argv){
    if(argc!=3)return 2;auto a=std::fopen(argv[1],"rb"),b=std::fopen(argv[2],"rb");if(!a||!b)return 2;
    unsigned n=0,failed=0;unsigned char expected[84];size_t got;
    while((got=std::fread(input,1,1472,a))!=0){
        if(got!=1472||std::fread(expected,1,84,b)!=84)return 3;test_evaluate();
        if(std::memcmp(expected,output,84)){if(failed<8){std::printf("mismatch %u:",n);for(unsigned j=0;j<84;++j)if(output[j]!=expected[j])std::printf(" %u:%02x/%02x",j,output[j],expected[j]);std::puts("");}++failed;}++n;
    }
    if(std::ferror(a)||std::fgetc(b)!=EOF||std::ferror(b))return 3;
    std::fclose(a);std::fclose(b);std::printf("cases=%u failures=%u\n",n,failed);return failed?1:0;
}
#endif
