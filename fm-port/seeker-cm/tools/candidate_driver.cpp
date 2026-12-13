#include "../optical_candidate.h"
using namespace wt_sensor;
alignas(8) static unsigned char input[276],output[48];
struct Trace {unsigned long long hash;};
static void bytes(Trace& t,const void* p,unsigned n){auto* b=static_cast<const unsigned char*>(p);for(unsigned i=0;i<n;++i){t.hash^=b[i];t.hash*=1099511628211ull;}}
static void integer(Trace& t,unsigned v){bytes(t,&v,4);}
static unsigned word(unsigned off){unsigned v;__builtin_memcpy(&v,input+off,4);return v;}
static float scalar(unsigned off){float v;__builtin_memcpy(&v,input+off,4);return v;}
static CandidatePose pose(void* c,float end){auto& t=*static_cast<Trace*>(c);integer(t,1);bytes(t,&end,4);CandidatePose p;__builtin_memcpy(&p,input,40);return p;}
static void bounds(void* c,int part,float* out){auto& t=*static_cast<Trace*>(c);integer(t,2);integer(t,unsigned(part));__builtin_memcpy(out,input+40,24);}
static void extent(void* c,float* out){auto& t=*static_cast<Trace*>(c);integer(t,3);__builtin_memcpy(out,input+64,24);}
static void signature(void* c,CandidateSignatureRequest& request,Record& out){
    auto& t=*static_cast<Trace*>(c);integer(t,4);bytes(t,&request,104);__builtin_memcpy(out.bytes,input+172,60);
    request.projected[3]=request.projected[3]*scalar(232);
    if(word(236)){for(unsigned i=0;i<3;++i){float v=-request.incoming[i];__builtin_memcpy(out.bytes+4+i*4,&v,4);}}
}
extern "C" unsigned char* test_input(){return input;}
extern "C" unsigned char* test_output(){return output;}
extern "C" unsigned test_evaluate(){
    static_assert(sizeof(CandidatePose)==40 && sizeof(CandidateSignatureRequest)==104,"wire ABI");
    float frame[12];__builtin_memcpy(frame,input+88,48);BandCandidate out;__builtin_memcpy(&out,input+240,36);
    Trace trace{14695981039346656037ull};CandidateServices s{&trace,pose,bounds,extent,signature};
    unsigned accepted=optical_candidate(word(136),scalar(144),frame,scalar(156),scalar(160),word(140),scalar(148),scalar(152),word(164)!=0,word(168)!=0,out,s);
    __builtin_memcpy(output,&accepted,4);__builtin_memcpy(output+4,&out,36);__builtin_memcpy(output+40,&trace.hash,8);return accepted;
}
#ifndef __wasm__
#include <cstdio>
#include <cstring>
int main(int argc,char** argv){
    if(argc!=3)return 2;FILE* f=std::fopen(argv[1],"rb");FILE* e=std::fopen(argv[2],"rb");if(!f||!e)return 2;
    unsigned cases=0,fail=0;unsigned char expected[48];
    while(std::fread(input,1,sizeof(input),f)==sizeof(input)){
        if(std::fread(expected,1,sizeof(expected),e)!=sizeof(expected))return 2;test_evaluate();
        if(std::memcmp(output,expected,sizeof(output))){if(fail<8){unsigned j=0;while(output[j]==expected[j])++j;std::fprintf(stderr,"case %u byte %u got %02x expected %02x\n",cases,j,output[j],expected[j]);}++fail;}++cases;
    }
    std::printf("{\"cases\":%u,\"mismatches\":%u}\n",cases,fail);return fail?1:0;
}
#endif
