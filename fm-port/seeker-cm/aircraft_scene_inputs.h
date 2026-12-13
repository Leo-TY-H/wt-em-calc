#pragma once
#include "aircraft_scene_source.h"
#include "ir_world_sources.h"
namespace wt_sensor {
struct AircraftCollisionRoot {
    float centre20c[3],radius218,radius_squared21c,bounds228[6];
};
//Current collision stream loader144ca5100 copies header0..11 toresource30/38,
//header32..55 toresource50/60 and header56 toresource68. Aircraft loading
//140dc7cf1..140dc7d56 copies these into the unit and squares the radius at
//140dc7d1f..23. This uses the installed collision header, not display meshes.
inline bool aircraft_collision_root(const unsigned char* header,unsigned bytes,AircraftCollisionRoot& output){
    if(!header || bytes<108)return false;AircraftCollisionRoot out;
    __builtin_memcpy(out.centre20c,header,12);__builtin_memcpy(out.bounds228,header+32,24);
    __builtin_memcpy(&out.radius218,header+56,4);out.radius_squared21c=out.radius218*out.radius218;output=out;return true;
}
inline void aircraft_bind_collision_root(const AircraftCollisionRoot& root,IrAircraftGeometry& geometry,IrWorldUnit& unit){
    __builtin_memcpy(geometry.cached_bounds228,root.bounds228,24);unit.radius_squared21c=root.radius_squared21c;
}
//Source-interface virtual+18 metadata is separate from signature opaque+38.
//The explicit registry slot determines the source interface's public identity.
inline int aircraft_source_identity_from_unit_word(unsigned short word8){
    unsigned value=0xffff0000u|(unsigned(word8)&0x7ffu);int result;__builtin_memcpy(&result,&value,4);return result;
}
}
