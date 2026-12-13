#include "../radar_support.h"
alignas(8) static unsigned char input[384],output[116];
static unsigned u(unsigned offset){unsigned v;__builtin_memcpy(&v,input+offset,4);return v;}
static float f(unsigned offset){float v;__builtin_memcpy(&v,input+offset,4);return v;}
extern "C" unsigned char* test_input(){return input;}
extern "C" unsigned char* test_output(){return output;}
extern "C" void test_evaluate(){
    wt_sensor::RadarDesignationProperties properties{};wt_sensor::RadarTrackingState state;
    wt_sensor::RadarTrackingOutput result;wt_sensor::RadarBodyFrame frame{};wt_sensor::RadarDesignation designation;
    __builtin_memcpy(&properties.tracking,input,124);properties.doppler_to_distance=f(292);properties.use_target_id=u(296);
    __builtin_memcpy(&state,input+124,88);__builtin_memcpy(frame.quaternion,input+212,16);
    __builtin_memcpy(frame.position,input+300,12);__builtin_memcpy(frame.velocity,input+312,12);frame.time=f(324);
    __builtin_memcpy(&designation,input+328,48);__builtin_memcpy(&result,input+268,20);
    float measurement[3];__builtin_memcpy(measurement,input+228,12);unsigned kind=u(256),status=0;float remainder=0.f;
    wt_sensor::RadarTrackingMath math;math.fused=u(288)!=0;
    if(kind==0)status=unsigned(wt_sensor::radar_tracking_measure(properties.tracking,state,frame.quaternion,measurement,
        f(240),f(244),f(248),f(252),u(260),u(264)!=0,result,math));
    else if(kind==1)wt_sensor::radar_tracking_coast(properties.tracking,state,frame.quaternion,f(248),u(264)!=0,result);
    else if(kind==2)status=wt_sensor::radar_activate_designation(properties,state,frame,designation)?0:2;
    else if(kind==3)status=unsigned(wt_sensor::radar_apply_designation(properties,state,frame,designation,f(248)));
    else if(kind==4)status=wt_sensor::radar_fmod(f(240),f(244),remainder)?0:2;
    else status=2;
    __builtin_memcpy(output,&state,88);__builtin_memcpy(output+88,&result,20);__builtin_memcpy(output+108,&status,4);__builtin_memcpy(output+112,&remainder,4);
}
#ifndef __wasm__
#include <cstdio>
#include <cstring>
int main(int argc,char** argv){
    if(argc!=3)return 2;auto a=std::fopen(argv[1],"rb"),b=std::fopen(argv[2],"rb");if(!a||!b)return 2;
    unsigned cases=0,failed=0;unsigned char expected[116];size_t got;
    while((got=std::fread(input,1,384,a))!=0){
        if(got!=384||std::fread(expected,1,116,b)!=116)return 3;test_evaluate();
        if(std::memcmp(output,expected,116)){if(failed<8){std::printf("mismatch %u:",cases);for(unsigned j=0;j<116;++j)if(output[j]!=expected[j])std::printf(" %u:%02x/%02x",j,output[j],expected[j]);std::puts("");}++failed;}++cases;
    }
    if(std::ferror(a)||std::fgetc(b)!=EOF||std::ferror(b))return 3;
    std::fclose(a);std::fclose(b);std::printf("cases=%u failures=%u\n",cases,failed);return failed?1:0;
}
#endif
