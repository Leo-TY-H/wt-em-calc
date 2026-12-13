#include "../aircraft_source.h"
using namespace wt_sensor;
alignas(8) static unsigned char input[1360],output[96];
static unsigned word(unsigned off){unsigned v;__builtin_memcpy(&v,input+off,4);return v;}
static float scalar(unsigned off){float v;__builtin_memcpy(&v,input+off,4);return v;}
static double wide(unsigned off){double v;__builtin_memcpy(&v,input+off,8);return v;}
struct Services {
    unsigned long long hash=14695981039346656037ull;unsigned calls=0;
    AircraftEngine engines[4]{};float nozzles[4][3][3];ThermalRow rows[4];
    AircraftSignatureState state;AircraftSignatureGlobals globals;AircraftSignatureQuery query;
    void bytes(const void* p,unsigned n){auto b=static_cast<const unsigned char*>(p);for(unsigned j=0;j<n;++j){hash^=b[j];hash*=1099511628211ull;}}
    void integer(unsigned v){bytes(&v,4);}void number(float v){bytes(&v,4);}void event(unsigned v){integer(v);++calls;}
    Services(){
        __builtin_memcpy(&query,input,140);__builtin_memcpy(rows,input+280,48);
        for(unsigned i=0;i<4;++i){unsigned a=328+i*136;auto& e=engines[i];
            e.properties={word(a),scalar(a+4),scalar(a+8),scalar(a+12),scalar(a+16),scalar(a+20),word(a+24),static_cast<unsigned char>(word(a+28))};
            e.omega=scalar(a+32);e.afterburner=word(a+36)!=0;e.nozzle_flag=static_cast<unsigned char>(word(a+40));e.nozzle_count=word(a+44);
            __builtin_memcpy(e.position,input+a+48,12);__builtin_memcpy(e.axis,input+a+60,12);__builtin_memcpy(nozzles[i],input+a+72,36);e.nozzles=nozzles[i];
            for(unsigned j=0;j<4;++j)e.turbine.bases[j]=scalar(a+108+j*4);e.turbine.maximum_afterburner=scalar(a+124);e.turbine.maximum_omega=scalar(a+128);
        }
        state={scalar(140),scalar(144),{static_cast<unsigned char>(word(188)),wide(152),wide(160),scalar(168),scalar(172),scalar(176)},engines,word(180),word(184)};
        globals={word(192),word(196),word(200),word(204),word(208),word(212),word(216),word(220),scalar(224),scalar(228),scalar(232),scalar(236),scalar(240),scalar(244),{scalar(248),scalar(252),scalar(256)},scalar(260),scalar(264),scalar(268),rows,word(272),word(276)!=0};
    }
    bool observation(unsigned observer,EngineObservation& out){
        event(1);integer(observer);
        for(unsigned j=0;j<state.engine_count;++j){out.omega[j]=engines[j].omega;out.afterburner[j]=static_cast<unsigned char>(word(328+j*136+36));}
        return true;
    }
    bool bounds(int part,float* out){event(2);integer(unsigned(part));__builtin_memcpy(out,input+944,24);return true;}
    bool body_signature(const float* aspect,const EngineObservation& observed,const float* origin,CandidateSignatureRequest&,Record& out){
        event(3);bytes(aspect,48);bytes(origin,12);integer(state.engine_count);
        for(unsigned j=0;j<state.engine_count;++j){number(observed.omega[j]);integer(observed.afterburner[j]);engines[j].omega=observed.omega[j];engines[j].afterburner=observed.afterburner[j]!=0;}
        __builtin_memcpy(query.aspect,aspect,48);__builtin_memcpy(query.origin,origin,12);
        AircraftSignatureRecord r;auto status=aircraft_signature(state,globals,query,r);if(status!=AircraftSignatureResult::ok)return false;
        __builtin_memcpy(out.bytes,&r,60);return true;
    }
    bool weapon_present(unsigned j){return input[976+j*16]!=0;}
    bool weapon_flag158(unsigned j){event(4);integer(j);return input[977+j*16]!=0;}
    bool weapon_rcs258(unsigned j,float aspect,float scale,float& out){
        event(5);integer(j);number(aspect);number(scale);out=0.f;
        if(!input[978+j*16] && input[977+j*16]==1)out=(scale*aspect)*scalar(980+j*16);
        return true;
    }
    bool auxiliary_signature(unsigned j,CandidateSignatureRequest&,Record& out){event(6+j);__builtin_memcpy(out.bytes,input+1168+j*60,60);return true;}
};
extern "C" unsigned char* test_input(){return input;}
extern "C" unsigned char* test_output(){return output;}
extern "C" void test_evaluate(){
    Services services;AircraftUnitSignatureState state{};__builtin_memcpy(state.aspect,input+36,48);
    state.field5b38=scalar(880);state.field1be0=scalar(884);state.metadata1690=word(888);state.entity88=word(892);state.flags90=word(896);
    __builtin_memcpy(&state.fieldf90,input+900,2);__builtin_memcpy(&state.kind8c,input+902,2);
    state.field1be8=input[904];state.bay_flag7da7=input[905];state.weapons_present=input[906]!=0;state.bay_fraction2b64=scalar(908);state.weapon_count=word(912);
    __builtin_memcpy(&state.count4fa0,input+916,4);float a[48]{},b[112]{};
    for(unsigned j=0;j<16;++j){a[j*3]=scalar(1040+j*4);b[j*7]=scalar(1104+j*4);}state.samples53e4=a;state.samples5148=b;
    AircraftUnitSignatureGlobals g{word(212),word(200),word(196),word(192),{scalar(932),scalar(936),scalar(940)},scalar(920),scalar(924),scalar(928),word(276)!=0};
    CandidateSignatureRequest request{};request.family=word(0);request.mask=word(4);request.source_scale=scalar(8);
    __builtin_memcpy(request.incoming,input+84,12);__builtin_memcpy(request.projected,input+108,12);request.projected[3]=scalar(972);__builtin_memcpy(request.frame_direction,input+120,12);request.cosine=scalar(132);request.distance=scalar(136);request.end=1.f/48.f;
    Record result;__builtin_memset(result.bytes,0xa5,60);unsigned status=unsigned(aircraft_unit_signature(state,g,word(968),request,result,services));
    __builtin_memcpy(output,&status,4);__builtin_memcpy(output+4,result.bytes,60);__builtin_memcpy(output+64,&services.hash,8);__builtin_memcpy(output+72,&services.calls,4);__builtin_memset(output+76,0,4);
    __builtin_memcpy(output+80,request.projected,16);
}
#if !defined(__wasm__)
#include <cstdio>
#include <cstring>
int main(int argc,char** argv){
    if(argc!=3)return 2;auto a=std::fopen(argv[1],"rb"),b=std::fopen(argv[2],"rb");if(!a||!b)return 2;
    unsigned n=0,failed=0;unsigned char expected[96];size_t got;
    while((got=std::fread(input,1,1360,a))!=0){if(got!=1360||std::fread(expected,1,96,b)!=96)return 3;test_evaluate();if(std::memcmp(expected,output,96)){if(failed<8)std::printf("mismatch %u\n",n);++failed;}++n;}
    if(std::ferror(a)||std::fgetc(b)!=EOF||std::ferror(b))return 3;
    std::fclose(a);std::fclose(b);std::printf("cases=%u failures=%u\n",n,failed);return failed?1:0;
}
#endif
