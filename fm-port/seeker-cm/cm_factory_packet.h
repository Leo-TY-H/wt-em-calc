#pragma once
#include "cm_factory_bind.h"
#include "cm_source.h"
namespace wt_sensor {
struct CmFactoryPacket {
 const unsigned char* bytes;const unsigned char* initialized;unsigned size;
};
inline bool cm_packet_written(const CmFactoryPacket& p,unsigned offset,unsigned count){
 if(!p.bytes||!p.initialized||offset>p.size||count>p.size-offset)return false;
 for(unsigned j=0;j<count;++j)if(!p.initialized[offset+j])return false;
 return true;
}
//The original numeric-child extractor returns allocation bytes AND a native
//write mask. Only these fields are admitted to the existing factory/source
//consumers; allocator preimage and unbound outer-wrapper resources remain out.
inline bool cm_factory_packet_numeric_ready(const CmFactoryPacket& p){
 const unsigned fields[][2]={{0xc,4},{0x2a0,4},{0x84,1},{0x160,8},{0x10c,12},{0x188,1},{0x868,4},
  {0x9ac,4},{0x9f0,4},{0xa28,8},{0xa30,8},{0x670,4},{0x678,4},
  {0x854,4},{0xa54,4},{0x848,1},{0x84c,4},{0xa50,4},{0x878,1},
  {0x860,4},{0x945,1},{0x940,4},{0x8e,1},{0xbc,4},{0x11c,1},{0xc8,1},
  {0x2b8,0x33d},{0x5f8,9}};
 for(const auto& f:fields)if(!cm_packet_written(p,f[0],f[1]))return false;
 if(cm_image_load<unsigned long long>(p.bytes,0x160))return false;
 unsigned count=cm_image_load<unsigned>(p.bytes,0x670);if(count>4)return false;
 for(unsigned j=0;j<count;++j){
  unsigned offset=0x678+j*0x68;
  if(!cm_packet_written(p,offset,4)||!cm_packet_written(p,offset+8,4))return false;
  unsigned stages=cm_image_load<unsigned>(p.bytes,offset+8);if(stages>4)return false;
  if(!cm_packet_written(p,offset+12,stages*20))return false;
 }
 return true;
}
inline bool cm_factory_packet_source(const CmFactoryPacket& p,CmSourceContext& source,
        ProjectileMotor (&motors)[4],unsigned char world35){
 if(world35>1||!cm_factory_packet_numeric_ready(p))return false;
 source.signature_properties=p.bytes+0x2b8;source.motor_count=cm_image_load<unsigned>(p.bytes,0x670);
 //Copy only fields actually read by current motor consumers. The reserved word,
 //unused stage slots and tail are semantic replay exclusions, not native zeros.
 for(unsigned j=0;j<source.motor_count;++j){
  const auto* raw=p.bytes+0x678+j*0x68;motors[j].start=cm_image_load<float>(raw,0);
  motors[j].count=cm_image_load<unsigned>(raw,8);
  for(unsigned k=0;k<motors[j].count;++k)__builtin_memcpy(&motors[j].stages[k],raw+12+k*20,20);
 }
 source.motors=motors;source.radar_cache_ready=true;source.properties_present=true;
 source.common_lifetime110=cm_image_load<float>(p.bytes,0x110);source.common_arm_time114=cm_image_load<float>(p.bytes,0x114);
 source.runtime.property8e=p.bytes[0x8e];source.runtime.property11c=p.bytes[0x11c];
 source.runtime.selected_emitter_flag=p.bytes[0xbc+2u*(unsigned(world35)^1u)];source.runtime.band_c8=p.bytes[0xc8];
 return true;
}
} // namespace wt_sensor
