#include "../ir_world_inertial.h"
alignas(8) static unsigned char input[604],output[104];
static wt_sensor::IrWorldNoiseTables tables;
static unsigned word(unsigned at){unsigned v;__builtin_memcpy(&v,input+at,4);return v;}
static int integer(unsigned at){int v;__builtin_memcpy(&v,input+at,4);return v;}
static float scalar(unsigned at){float v;__builtin_memcpy(&v,input+at,4);return v;}
extern "C" unsigned char* test_input(){return input;}
extern "C" unsigned char* test_output(){return output;}
extern "C" void test_evaluate(){
    wt_sensor::IrInertialProperties props;wt_sensor::IrInertialState state;wt_sensor::IrWorldDesignation records[4];
    __builtin_memcpy(&props,input,20);__builtin_memcpy(&state,input+20,44);__builtin_memcpy(records,input+256,320);
    wt_sensor::IrInertialView view{};view.records=records;view.count=word(252);__builtin_memcpy(view.origin,input+64,12);__builtin_memcpy(view.quaternion,input+76,16);__builtin_memcpy(view.velocity,input+92,12);
    wt_sensor::IrInertialUpdate request{};__builtin_memcpy(request.origin,input+104,12);__builtin_memcpy(request.quaternion,input+116,16);__builtin_memcpy(request.velocity,input+132,12);__builtin_memcpy(request.direction,input+144,12);__builtin_memcpy(request.angular_rate,input+156,12);
    request.use_seeker=word(168)&1;request.range_valid=word(168)&2;request.designation_valid=word(168)&4;request.distance=scalar(172);request.radial_speed=scalar(176);__builtin_memcpy(request.designation_point,input+180,12);__builtin_memcpy(request.designation_velocity,input+192,12);
    request.channel_first=integer(204);request.channel_last=integer(208);request.source_mask=word(212);request.time=scalar(216);request.dt=scalar(220);request.lag_limit=scalar(224);
    wt_sensor::ir_initialize_noise(tables,word(228));float angles[2],rate[3],provider_origin[3],provider_velocity[3];__builtin_memcpy(angles,input+232,8);__builtin_memcpy(rate,input+240,12);__builtin_memcpy(provider_origin,input+576,12);__builtin_memcpy(provider_velocity,input+588,12);
    auto projection=wt_sensor::ir_inertial_project(state,request.origin,request.velocity,provider_origin,provider_velocity,scalar(600));
    unsigned success=wt_sensor::ir_inertial_update(props,state,view,request,&tables,angles,rate);__builtin_memcpy(output,&state,44);__builtin_memcpy(output+44,angles,8);__builtin_memcpy(output+52,rate,12);
    unsigned valid=projection.valid;__builtin_memcpy(output+64,&valid,4);__builtin_memcpy(output+68,projection.direction,12);__builtin_memcpy(output+80,projection.rate,12);__builtin_memcpy(output+92,&projection.distance,4);__builtin_memcpy(output+96,&projection.closure,4);__builtin_memcpy(output+100,&success,4);
}
#if !defined(__wasm__)
#include <cstdio>
#include <cstring>
int main(int argc,char** argv){
    if(argc!=3)return 2;auto a=std::fopen(argv[1],"rb"),b=std::fopen(argv[2],"rb");if(!a||!b)return 2;
    unsigned n=0,failures=0;unsigned char expected[104];size_t got;
    while((got=std::fread(input,1,604,a))!=0){if(got!=604||std::fread(expected,1,104,b)!=104)return 3;test_evaluate();if(std::memcmp(expected,output,104)){if(failures<8){std::printf("mismatch %u",n);for(unsigned j=0;j<104;++j)if(output[j]!=expected[j])std::printf(" %u:%02x/%02x",j,output[j],expected[j]);std::puts("");}++failures;}++n;}
    if(std::ferror(a)||std::fgetc(b)!=EOF||std::ferror(b))return 3;std::fclose(a);std::fclose(b);std::printf("cases=%u failures=%u\n",n,failures);return failures?1:0;
}
#endif
