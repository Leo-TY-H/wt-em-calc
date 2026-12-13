#include "../radar_support_sensor_source.h"
alignas(16) static unsigned char input[144],output[68];
static unsigned word(unsigned at){unsigned v;__builtin_memcpy(&v,input+at,4);return v;}
static int integer(unsigned at){int v;__builtin_memcpy(&v,input+at,4);return v;}
static float real(unsigned at){float v;__builtin_memcpy(&v,input+at,4);return v;}
extern "C" unsigned char* test_input(){return input;}
extern "C" unsigned char* test_output(){return output;}
extern "C" void test_evaluate(){using namespace wt_sensor;RadarAircraftSensorSource s{};
 s.kind=RadarAircraftSensorKind(word(0));s.bound=true;s.native_class_domain_verified=word(132)!=0;
 s.enabled85a8=input[16];s.transceiver85ac=integer(20);s.scan85b0=integer(24);s.signal85b4=integer(28);s.illumination85b8=integer(32);s.secondary85bc=integer(36);
 RadarSensorEmitterRow rows[3];for(unsigned j=0;j<3;++j){unsigned at=40+j*16;rows[j]={integer(at),word(at+4),real(at+8),real(at+12)};}
 s.transceivers=rows;s.transceiver_count=1;s.illuminators=rows+1;s.illuminator_count=2;s.disabled34=input[88];s.active64=input[92];s.duration68=real(96);s.lds_bands=word(100);s.lds_power=real(104);s.lds_primary_mask=word(108);s.lds_secondary_mask=word(112);s.lds_globals_bound=true;
 CandidateSignatureRequest q{};q.family=word(8);q.mask=word(12);__builtin_memcpy(q.incoming,input+116,12);float maximum=0.f;Record record{};
 bool ok=radar_sensor_maximum(&s,q.family,q.mask,1.f,maximum);if(word(4)==0)ok=radar_sensor_signature(&s,q,record)&&ok;
 __builtin_memcpy(output,&maximum,4);__builtin_memcpy(output+4,&record,60);unsigned status=ok?0:2;__builtin_memcpy(output+64,&status,4);
}
#ifndef __wasm__
#include <cstdio>
int main(int argc,char** argv){if(argc!=3)return 2;FILE* f=std::fopen(argv[1],"rb"),*e=std::fopen(argv[2],"rb");if(!f||!e)return 3;unsigned count=0,failed=0;unsigned char expected[68];while(std::fread(input,1,sizeof(input),f)==sizeof(input)){if(std::fread(expected,1,sizeof(expected),e)!=sizeof(expected))return 4;test_evaluate();if(__builtin_memcmp(expected,output,sizeof(output))){if(failed<8){std::printf("mismatch %u:",count);for(unsigned j=0;j<68;++j)if(output[j]!=expected[j])std::printf(" %u:%02x/%02x",j,output[j],expected[j]);std::puts("");}++failed;}++count;}std::printf("cases=%u mismatches=%u\n",count,failed);std::fclose(f);std::fclose(e);return failed?1:0;}
#endif
