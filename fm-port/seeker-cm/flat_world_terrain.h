#pragma once
#include "flat_world_machine.h"
namespace wt_sensor {
// Scenario geometry, not missile tuning. All values must be supplied by the
// world owner. Height samples and vertical offset are fixed at zero by the
// requested flat-ground world. Bounds describe the native heightfield tile;
// the enclosing infinite-world adapter must select a tile covering its query.
struct FlatTerrainGeometry {
    float bounds_xz[4],origin_xz[2],cell_size,height_quantum;
    unsigned samples_x,samples_z;unsigned char block_shift;
};
struct FlatTerrainScratch {
    unsigned char stack[8192],io[96];radar_lift::Region regions[128];
};
enum class FlatTerrainDependency {none,configuration,memory,instruction_limit};
struct FlatTerrainContext {
    FlatTerrainGeometry geometry{};unsigned char header[256]{};
    unsigned long long header_zero_bytes=0,packed_zero_bytes=0;
    FlatTerrainScratch* scratch=nullptr;unsigned long long instruction_limit=0,last_instructions=0;
    bool bound=false;FlatTerrainDependency dependency=FlatTerrainDependency::configuration;
};
inline bool flat_terrain_configure(FlatTerrainContext& context,const FlatTerrainGeometry& config,FlatTerrainScratch& scratch,unsigned long long instruction_limit){
    if(!(config.cell_size>0.f && config.cell_size<=3.4028234663852886e38f) || !(config.height_quantum>0.f && config.height_quantum<=3.4028234663852886e38f) || config.block_shift>8 || !config.samples_x || !config.samples_z || config.samples_x>=0x80000000u || config.samples_z>=0x80000000u)return false;
    for(float v:config.bounds_xz)if(!(v<=3.4028234663852886e38f && v>=-3.4028234663852886e38f))return false;
    for(float v:config.origin_xz)if(!(v<=3.4028234663852886e38f && v>=-3.4028234663852886e38f))return false;
    if(!(config.bounds_xz[0]<=config.bounds_xz[2]) || !(config.bounds_xz[1]<=config.bounds_xz[3]))return false;
    unsigned block=1u<<config.block_shift;unsigned long long columns=(static_cast<unsigned long long>(config.samples_x)+block-1)/block,rows=(static_cast<unsigned long long>(config.samples_z)+block-1)/block;
    if(!columns || columns>0xffff || !rows || columns*rows>0xffffffffull)return false;
    FlatTerrainContext out;out.geometry=config;out.scratch=&scratch;out.instruction_limit=instruction_limit;out.bound=true;out.dependency=FlatTerrainDependency::none;
    float low[4]={config.bounds_xz[0],0.f,config.bounds_xz[1],0.f},high[4]={config.bounds_xz[2],0.f,config.bounds_xz[3],0.f};
    __builtin_memcpy(out.header,low,16);__builtin_memcpy(out.header+0x10,high,16);__builtin_memcpy(out.header+0x40,config.bounds_xz,16);
    __builtin_memcpy(out.header+0x50,low,12);__builtin_memcpy(out.header+0x5c,high,12);__builtin_memcpy(out.header+0x68,config.origin_xz,8);__builtin_memcpy(out.header+0x78,&config.cell_size,4);
    __builtin_memcpy(out.header+0x84,&config.height_quantum,4);__builtin_memcpy(out.header+0x88,&config.samples_x,4);__builtin_memcpy(out.header+0x8c,&config.samples_z,4);
    unsigned long long headers=0x3000000000ull,data=0x4000000000ull;__builtin_memcpy(out.header+0xd8,&headers,8);__builtin_memcpy(out.header+0xe0,&data,8);
    out.header[0xe8]=config.block_shift;out.header[0xea]=static_cast<unsigned char>(block-1);out.header[0xeb]=2*config.block_shift;unsigned short row_count=static_cast<unsigned short>(columns);__builtin_memcpy(out.header+0xec,&row_count,2);
    // Header uint32 low16 is base height and high16 is height range. Uniform
    // zero blocks are the actual compressed-data representation, not a ray
    // shortcut. Read-only virtual zero spans avoid materializing a huge map.
    out.header_zero_bytes=columns*rows*4;out.packed_zero_bytes=(columns*rows)<<(2*config.block_shift);
    // Native+f8==0 selects its ordinary cell traversal, without an HLOD tree.
    context=out;return true;
}
inline bool flat_terrain_machine(FlatTerrainContext& context,radar_lift::Machine& machine){
    using namespace radar_lift;if(!context.bound || !context.scratch){context.dependency=FlatTerrainDependency::configuration;return false;}auto& s=*context.scratch;
    unsigned count=flat_lift::append_constants(s.regions,128);if(!count || count>123){context.dependency=FlatTerrainDependency::configuration;return false;}
    s.regions[count++]={0x100000,context.header,256,false};s.regions[count++]={0x3000000000ull,nullptr,context.header_zero_bytes,false,true};s.regions[count++]={0x4000000000ull,nullptr,context.packed_zero_bytes,false,true};
    s.regions[count++]={0x102000,s.io,96,true};s.regions[count++]={0x200000,s.stack,sizeof(s.stack),true};__builtin_memset(s.stack,0,sizeof(s.stack));
    machine.regions=s.regions;machine.region_count=count;machine.instruction_limit=context.instruction_limit;machine.g[1]=0x100000;machine.g[4]=0x201ef8;context.last_instructions=0;context.dependency=FlatTerrainDependency::none;return true;
}
inline bool flat_terrain_finish(FlatTerrainContext& context,const radar_lift::Machine& machine,bool completed){
    context.last_instructions=machine.instructions;if(completed && !machine.failed)return true;
    context.dependency=machine.instruction_limit && machine.instructions>machine.instruction_limit?FlatTerrainDependency::instruction_limit:FlatTerrainDependency::memory;return false;
}
// Full143bf1b00 ->143bf6b40 ->14348d970 ->14348de30. Its original fifth/sixth
// arguments are the optional normal pointer and culling byte (SP+28/+30),
// omitted from some decompiler signatures but forwarded at143bf22dc..22f0.
inline bool flat_terrain_ray(void* pointer,const float* origin,const float* direction,float& distance,float* normal,bool cull_backfaces,bool& hit){
    if(!pointer || !origin || !direction)return false;auto& context=*static_cast<FlatTerrainContext*>(pointer);radar_lift::Machine machine;
    if(!flat_terrain_machine(context,machine))return false;auto& s=*context.scratch;__builtin_memset(s.io,0,sizeof(s.io));__builtin_memcpy(s.io,origin,12);__builtin_memcpy(s.io+16,direction,12);__builtin_memcpy(s.io+32,&distance,4);if(normal)__builtin_memcpy(s.io+48,normal,12);
    machine.g[2]=0x102000;machine.g[8]=0x102010;machine.g[9]=0x102020;machine.write(machine.g[4]+0x28,normal?0x102030:0,8);machine.write(machine.g[4]+0x30,cull_backfaces,1);
    if(!flat_terrain_finish(context,machine,flat_lift::ray_heightfield(machine)))return false;
    bool native_hit=(machine.g[0]&255)!=0;__builtin_memcpy(&distance,s.io+32,4);if(normal)__builtin_memcpy(normal,s.io+48,12);hit=native_hit;return true;
}
// Full143bf1660 ->143bf67e0/143bf6530. No direct plane equation or fabricated
// upward normal replaces the native interpolation and normalization ordering.
inline bool flat_terrain_height(void* pointer,float x,float z,float& height,float* normal,bool& present){
    if(!pointer)return false;auto& context=*static_cast<FlatTerrainContext*>(pointer);radar_lift::Machine machine;if(!flat_terrain_machine(context,machine))return false;auto& s=*context.scratch;__builtin_memset(s.io,0,sizeof(s.io));__builtin_memcpy(s.io+64,&x,4);__builtin_memcpy(s.io+68,&z,4);__builtin_memcpy(s.io+72,&height,4);if(normal)__builtin_memcpy(s.io+48,normal,12);
    machine.g[2]=0x102040;machine.g[8]=0x102048;machine.g[9]=normal?0x102030:0;
    if(!flat_terrain_finish(context,machine,flat_lift::height_normal(machine)))return false;
    bool native_present=(machine.g[0]&255)!=0;__builtin_memcpy(&height,s.io+72,4);if(normal)__builtin_memcpy(normal,s.io+48,12);present=native_present;return true;
}
}
