#include "../ir_world_aircraft_geometry.h"
#include "../optical_observation.h"
using namespace wt_sensor;
alignas(16) static unsigned char input[144],output[44];
extern "C" unsigned char* test_input(){return input;}extern "C" unsigned char* test_output(){return output;}
extern "C" void test_evaluate(){
    float origin[3],matrix[12];CandidatePose pose;IrAircraftMeshNode node{};__builtin_memcpy(origin,input,12);__builtin_memcpy(&pose,input+12,40);__builtin_memcpy(node.local_bounds,input+52,24);__builtin_memcpy(&node.radius,input+76,4);__builtin_memcpy(matrix,input+80,48);node.current_matrix=matrix;
    node.shape=static_cast<unsigned char>(image_word(input,128));node.state_flags=static_cast<unsigned char>(image_word(input,132));node.index_count=image_word(input,136);unsigned flags=image_word(input,140);node.resource_present=flags&1;node.index_in_resource=flags&2;node.index_in_state=flags&4;
    float bounds[6];unsigned result=ir_aircraft_mesh_bounds(node,bounds);auto part=ir_aircraft_part_direction(origin,pose,node.local_bounds);__builtin_memcpy(output,bounds,24);__builtin_memcpy(output+24,&part,16);image_word_set(output,40,result);
}
#if !defined(__wasm__)
#include <cstdio>
#include <cstring>
int main(int argc,char** argv){if(argc!=3)return 2;auto a=std::fopen(argv[1],"rb"),b=std::fopen(argv[2],"rb");if(!a||!b)return 2;unsigned count=0,failures=0;unsigned char expected[44];size_t got;
    while((got=std::fread(input,1,sizeof(input),a))!=0){if(got!=sizeof(input)||std::fread(expected,1,sizeof(expected),b)!=sizeof(expected))return 3;test_evaluate();if(std::memcmp(output,expected,sizeof(output))){if(failures<8){std::printf("mismatch %u",count);for(unsigned j=0;j<44;++j)if(output[j]!=expected[j])std::printf(" %u:%02x/%02x",j,output[j],expected[j]);std::puts("");}++failures;}++count;}
    if(std::ferror(a)||std::fgetc(b)!=EOF||std::ferror(b))return 3;std::printf("cases=%u failures=%u\n",count,failures);return failures?1:0;}
#endif
