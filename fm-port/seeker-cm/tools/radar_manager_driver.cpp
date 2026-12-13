#include "../radar_manager.h"
alignas(16) static unsigned char input[1680],output[200];
static unsigned word(unsigned at){unsigned v;__builtin_memcpy(&v,input+at,4);return v;}
static float scalar(unsigned at){float v;__builtin_memcpy(&v,input+at,4);return v;}
struct Services {
    unsigned calls=0;unsigned long long digest=14695981039346656037ull;
    void bytes(const void* p,unsigned count){auto* v=static_cast<const unsigned char*>(p);for(unsigned j=0;j<count;++j){digest^=v[j];digest*=1099511628211ull;}}
    bool observe(unsigned channel,bool collect,wt_sensor::RadarTrackingState& state,const wt_sensor::RadarBodyFrame&,const wt_sensor::RadarBodyFrame&,wt_sensor::RadarObservationResult& out,wt_sensor::RadarReportBuffer& report){
        ++calls;bytes(&state,88);bytes(&channel,4);unsigned collected=collect;bytes(&collected,4);if(channel>1)return false;unsigned at=1440+channel*120;
        out.available=word(at)!=0;__builtin_memcpy(out.measurement,input+at+4,12);out.range=scalar(at+16);out.closure=scalar(at+20);out.strength=scalar(at+24);__builtin_memcpy(&out.target_id,input+at+28,4);out.channel=channel;
        __builtin_memcpy(reinterpret_cast<unsigned char*>(&state)+68,input+at+32,20);report.count=collect?word(at+52):0;if(report.count>8)return false;if(report.count)__builtin_memcpy(report.slots,input+at+56,report.count*8);return true;
    }
    bool search(const wt_sensor::RadarSeekerProperties&,wt_sensor::RadarTrackingState&,const wt_sensor::RadarBodyFrame&,const wt_sensor::RadarBodyFrame&,wt_sensor::RadarObservationResult&,wt_sensor::RadarReportBuffer&){return false;}
};
extern "C" unsigned char* test_input(){return input;}
extern "C" unsigned char* test_output(){return output;}
extern "C" void test_evaluate(){using namespace wt_sensor;RadarSeekerProperties p;RadarTrackingState state;RadarBodyFrame previous,body;RadarDesignation designation;RadarModeOutput out{};Services services;RadarTrackingMath math;
    bool loaded=radar_properties_view(input,1032,p);__builtin_memcpy(&state,input+1032,88);__builtin_memcpy(&previous,input+1120,44);__builtin_memcpy(&body,input+1164,44);__builtin_memcpy(&designation,input+1208,48);__builtin_memcpy(&out.head,input+1352,20);__builtin_memcpy(&out.reported,input+1372,68);
    RadarModeSettings settings{scalar(1340),static_cast<unsigned char>(word(1332)),word(1336)!=0};math.fused=word(1344)!=0;
    unsigned status=loaded?unsigned(radar_mode_update(p,state,previous,body,word(1320),designation,word(1328)!=0,scalar(1324),settings,out,services,math)):1;
    __builtin_memcpy(output,&state,88);__builtin_memcpy(output+88,&out.head,20);unsigned tracking=out.tracking;__builtin_memcpy(output+108,&tracking,4);__builtin_memcpy(output+112,&out.strength,4);__builtin_memcpy(output+116,&out.reported,68);__builtin_memcpy(output+184,&services.calls,4);__builtin_memcpy(output+188,&services.digest,8);__builtin_memcpy(output+196,&status,4);
}
#ifndef __wasm__
#include <cstdio>
int main(int argc,char** argv){if(argc!=3)return 2;FILE* f=std::fopen(argv[1],"rb"),*e=std::fopen(argv[2],"rb");if(!f||!e)return 3;unsigned count=0,failed=0;unsigned char expected[200];while(std::fread(input,1,sizeof(input),f)==sizeof(input)){if(std::fread(expected,1,sizeof(expected),e)!=sizeof(expected))return 4;test_evaluate();if(__builtin_memcmp(expected,output,sizeof(output))){if(failed<8){std::printf("mismatch %u:",count);for(unsigned j=0;j<200;++j)if(output[j]!=expected[j])std::printf(" %u:%02x/%02x",j,output[j],expected[j]);std::puts("");}++failed;}++count;}std::printf("cases=%u mismatches=%u\n",count,failed);std::fclose(f);std::fclose(e);return failed?1:0;}
#endif
