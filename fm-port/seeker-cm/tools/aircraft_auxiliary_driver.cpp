#include "../aircraft_auxiliary.h"
using namespace wt_sensor;
alignas(16) static unsigned char input[512],output[180];
static unsigned word(unsigned at){unsigned v;__builtin_memcpy(&v,input+at,4);return v;}
static float scalar(unsigned at){float v;__builtin_memcpy(&v,input+at,4);return v;}
static bool child(void* p,CandidateSignatureRequest&,Record& out){__builtin_memcpy(out.bytes,p,60);return true;}
extern "C" unsigned char* test_input(){return input;}
extern "C" unsigned char* test_output(){return output;}
extern "C" void test_evaluate(){
    CandidateSignatureRequest q{};q.family=word(0);q.mask=word(4);__builtin_memcpy(q.incoming,input+24,12);
    AircraftUnitSignatureGlobals g{};g.engine_ir_mask=word(8);g.body_ir_mask=word(12);g.engine_fire_brightness0cc=scalar(16);g.fire_brightness074=scalar(20);
    AircraftAuxiliarySource a[2]={{input+272,child,nullptr},{input+332,child,nullptr}},b[2]={{input+392,child,nullptr},{input+452,child,nullptr}};
    Record records[3];aircraft_auxiliary_signature({a,word(68),true},0x94,q,records[0]);aircraft_auxiliary_signature({b,word(72),true},0x12,q,records[1]);
    AircraftSpecialSignature s{};s.bound=true;s.enabled5360=static_cast<unsigned char>(word(36));s.signal2464=scalar(40);
    __builtin_memcpy(s.position2468,input+44,12);__builtin_memcpy(s.extents2474,input+56,12);s.bone_count24a8=word(76);
    AircraftFireBone bones[3];unsigned long long active[3];float matrices[2][16];
    __builtin_memcpy(bones,input+80,24);__builtin_memcpy(active,input+116,24);__builtin_memcpy(matrices,input+144,128);
    s.bones2498=bones;s.active_parts1860=active;s.matrices=matrices;s.matrix_count=2;__builtin_memcpy(s.model_offset,input+104,12);
    aircraft_special_signature(s,g,q,records[2]);__builtin_memcpy(output,records,180);
}
#ifndef __wasm__
#include <cstdio>
#include <cstring>
int main(int argc,char** argv){
    if(argc!=3)return 2;auto f=std::fopen(argv[1],"rb"),e=std::fopen(argv[2],"rb");if(!f||!e)return 2;
    unsigned count=0,failed=0;unsigned char expected[180];size_t n;
    while((n=std::fread(input,1,512,f))){if(n!=512||std::fread(expected,1,180,e)!=180)return 3;test_evaluate();
        if(std::memcmp(output,expected,180)){if(failed<8){unsigned j=0;while(output[j]==expected[j])++j;std::printf("case %u byte %u got %02x expected %02x\n",count,j,output[j],expected[j]);}++failed;}++count;}
    if(std::ferror(f)||std::ferror(e)||std::fgetc(e)!=EOF)return 3;
    std::printf("cases=%u failures=%u\n",count,failed);return failed?1:0;
}
#endif
