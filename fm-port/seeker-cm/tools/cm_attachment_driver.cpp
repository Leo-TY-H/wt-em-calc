#include "../cm_attachment_getter.h"
alignas(8) static unsigned char input[784],output[64];
static unsigned word(unsigned n){unsigned v;__builtin_memcpy(&v,input+n,4);return v;}
static int integer(unsigned n){int v;__builtin_memcpy(&v,input+n,4);return v;}
static float number(unsigned n){float v;__builtin_memcpy(&v,input+n,4);return v;}
static double wide(unsigned n){double v;__builtin_memcpy(&v,input+n,8);return v;}
struct Services:wt_sensor::CmAttachmentMath {
    unsigned count=0,capacities=0,available=0;unsigned long long events=0;
    void event(unsigned code){++count;events=(events<<4)|code;}
    bool cosine(float value,bool fused,float& out){event(1);return wt_sensor::CmAttachmentMath::cosine(value,fused,out);}
    bool sine(float value,bool fused,float& out){event(2);return wt_sensor::CmAttachmentMath::sine(value,fused,out);}
    bool animation_enabled(){event(3);return word(12)&32;}
    int capacity(){event(4);return integer((capacities++)?28:24);}
    int available_selected(){event(5);const unsigned offsets[3]={32,36,80};unsigned index=available++;return integer(offsets[index<3?index:2]);}
    double time(){event(6);wt_sensor::CmAttachmentClock c{input[72]!=0,input[73],input[74],input[75]!=0,input[76],wide(48),wide(40),wide(56)};return wt_sensor::cm_attachment_clock(c);}
};
extern "C" unsigned char* test_input(){return input;}
extern "C" unsigned char* test_output(){return output;}
extern "C" void test_evaluate(){
    Services service;float gun[60],caller[12],mount[12],fallback[12],hook[16],emitters[4][12],result[12];
    __builtin_memcpy(gun,input+96,240);__builtin_memcpy(caller,input+336,48);__builtin_memcpy(mount,input+384,48);__builtin_memcpy(fallback,input+432,48);__builtin_memcpy(hook,input+480,64);__builtin_memcpy(emitters,input+544,192);__builtin_memcpy(result,input+736,48);
    unsigned kind=word(0),flags=word(12),status=0;
    if(kind==1)status=service.cosine(number(8),word(4)!=0,result[0])?0:1;
    else{
        if(kind==0)status=wt_sensor::cm_attachment_frame_with_math(gun,flags&1,number(8),word(4)!=0,result,service)?0:1;
        else{
            wt_sensor::CmAttachmentInput p{gun,caller,mount,fallback,emitters,word(20),4,flags&2?hook:nullptr,bool(flags&4),bool(flags&8),bool(flags&1),number(8),word(4)!=0,integer(16),bool(flags&16),static_cast<unsigned char>(bool(flags&64)),number(64),number(68)};
            if(kind==3)status=unsigned(wt_sensor::cm_launch_attachment(p,integer(16),service,result));
            else status=unsigned(wt_sensor::cm_attachment_getter(p,service,result));
        }
    }
    __builtin_memcpy(output,&status,4);__builtin_memcpy(output+4,result,48);__builtin_memcpy(output+52,&service.count,4);__builtin_memcpy(output+56,&service.events,8);
}
#if !defined(__wasm__)
#include <cstdio>
#include <cstring>
int main(int argc,char** argv){
    if(argc!=3)return 2;auto a=std::fopen(argv[1],"rb"),b=std::fopen(argv[2],"rb");if(!a||!b)return 2;unsigned n=0,failed=0;unsigned char expected[64];size_t got;
    while((got=std::fread(input,1,784,a))!=0){if(got!=784||std::fread(expected,1,64,b)!=64)return 3;test_evaluate();if(std::memcmp(expected,output,64)){if(failed<8){std::printf("mismatch %u",n);for(unsigned k=0;k<64;++k)if(expected[k]!=output[k])std::printf(" %u:%02x/%02x",k,output[k],expected[k]);std::puts("");}++failed;}++n;}
    if(std::ferror(a)||std::fgetc(b)!=EOF||std::ferror(b))return 3;std::fclose(a);std::fclose(b);std::printf("cases=%u failures=%u\n",n,failed);return failed?1:0;
}
#endif
