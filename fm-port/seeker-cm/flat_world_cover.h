#pragma once
#include "flat_world_terrain.h"
namespace wt_sensor {
//All fields are explicit scene-storage encoding and belong in replay metadata.
//They are not authored missile/aircraft constants or fitted physics parameters.
struct FlatInfiniteEncoding {
    float grid_anchor_xz[2],cell_size,height_quantum;
    unsigned tile_cells_x,tile_cells_z,border_cells;
    unsigned char block_shift;
};
enum class FlatCoverDependency:unsigned {none,encoding,nonfinite_query,index_precision,native_extent,coverage};
struct FlatInfiniteWorld {
    FlatInfiniteEncoding encoding{};FlatTerrainScratch* scratch=nullptr;
    unsigned long long instruction_limit=0,queries=0,rebindings=0;
    long long lower_cell[2]{},upper_cell[2]{};
    bool bound=false;FlatCoverDependency dependency=FlatCoverDependency::encoding;
};
inline bool flat_cover_finite(float value){return value<=3.4028234663852886e38f && value>=-3.4028234663852886e38f;}
inline bool flat_infinite_configure(FlatInfiniteWorld& world,const FlatInfiniteEncoding& encoding,
        FlatTerrainScratch& scratch,unsigned long long instruction_limit){
    if(!flat_cover_finite(encoding.grid_anchor_xz[0]) || !flat_cover_finite(encoding.grid_anchor_xz[1]) ||
       !flat_cover_finite(encoding.cell_size) || !(encoding.cell_size>0.f) ||
       !flat_cover_finite(encoding.height_quantum) || !(encoding.height_quantum>0.f) ||
       encoding.block_shift>8 || !encoding.tile_cells_x || !encoding.tile_cells_z || !encoding.border_cells)return false;
    unsigned block=1u<<encoding.block_shift;
    if(encoding.tile_cells_x%block || encoding.tile_cells_z%block)return false;
    world.encoding=encoding;world.scratch=&scratch;world.instruction_limit=instruction_limit;world.bound=true;world.dependency=FlatCoverDependency::none;return true;
}
//Storage coordinates use exact double integer arithmetic through2^52, then
//become the native float32 header. The native ray/interpolation arithmetic is
//unchanged. Unrepresentable encoding is a dependency, never a terrain miss.
inline bool flat_cover_axis(float first,float last,float anchor,float cell,unsigned tile,unsigned border,
        long long& low_cell,long long& high_cell,unsigned& samples,float& origin,float& maximum){
    double a=(double(first)-double(anchor))/double(cell),b=(double(last)-double(anchor))/double(cell);
    double low=__builtin_floor((a<b?a:b))-double(border),high=__builtin_ceil((a>b?a:b))+double(border);
    low=__builtin_floor(low/double(tile))*double(tile);high=__builtin_ceil(high/double(tile))*double(tile);
    //2^52 is the exact-integer transport limit, not a world-coordinate bound.
    if(!(low>=-4503599627370496. && high<=4503599627370496. && high>low))return false;
    double span=high-low;if(!(span<2147483647.))return false; //Native signed32 sample coordinates.
    low_cell=static_cast<long long>(low);high_cell=static_cast<long long>(high);samples=static_cast<unsigned>(span)+1;
    origin=float(double(anchor)+low*double(cell));
    //Native local sample construction is origin + cell_index*cell_size.
    //Use that same separate float multiply/add to encode the tile's upperedge.
    maximum=origin+float(samples-1)*cell;
    if(!(flat_cover_finite(origin) && flat_cover_finite(maximum) && origin<first && origin<last && maximum>first && maximum>last))return false;
    //143bf1660 converts (coordinate-origin)*(1/cell) with floor. Require
    //both endpoints to leave the native+1 interpolation samples inbounds.
    float inverse=1.f/cell;float endpoints[2]={first,last};
    for(float point:endpoints){float coordinate=(point-origin)*inverse;
        if(!(coordinate>=0.f && coordinate<2147483648.f))return false;
        unsigned index=static_cast<unsigned>(__builtin_floorf(coordinate));if(index>=samples-1)return false;
    }
    return true;
}
//Root FlatWorldContext.cover callback. Invoke for every query, rather than
//reusing an arbitrary earlier containing tile. This makes geometry independent
//of unrelated ray order and introduces no finite visible-world edge.
inline bool flat_infinite_cover(void* pointer,const float* first,const float* last,FlatTerrainContext& terrain){
    if(!pointer || !first || !last)return false;auto& world=*static_cast<FlatInfiniteWorld*>(pointer);++world.queries;
    if(!world.bound || !world.scratch){world.dependency=FlatCoverDependency::encoding;return false;}
    if(!flat_cover_finite(first[0]) || !flat_cover_finite(first[2]) || !flat_cover_finite(last[0]) || !flat_cover_finite(last[2])){world.dependency=FlatCoverDependency::nonfinite_query;return false;}
    const auto& e=world.encoding;FlatTerrainGeometry geometry{};geometry.cell_size=e.cell_size;geometry.height_quantum=e.height_quantum;geometry.block_shift=e.block_shift;
    long long low[2],high[2];
    if(!flat_cover_axis(first[0],last[0],e.grid_anchor_xz[0],e.cell_size,e.tile_cells_x,e.border_cells,low[0],high[0],geometry.samples_x,geometry.origin_xz[0],geometry.bounds_xz[2]) ||
       !flat_cover_axis(first[2],last[2],e.grid_anchor_xz[1],e.cell_size,e.tile_cells_z,e.border_cells,low[1],high[1],geometry.samples_z,geometry.origin_xz[1],geometry.bounds_xz[3])){world.dependency=FlatCoverDependency::index_precision;return false;}
    geometry.bounds_xz[0]=geometry.origin_xz[0];geometry.bounds_xz[1]=geometry.origin_xz[1];
    bool same=terrain.bound && terrain.scratch==world.scratch && terrain.instruction_limit==world.instruction_limit &&
        terrain.geometry.samples_x==geometry.samples_x && terrain.geometry.samples_z==geometry.samples_z && terrain.geometry.block_shift==geometry.block_shift &&
        terrain.geometry.cell_size==geometry.cell_size && terrain.geometry.height_quantum==geometry.height_quantum;
    for(unsigned j=0;j<4 && same;++j)same=terrain.geometry.bounds_xz[j]==geometry.bounds_xz[j];
    for(unsigned j=0;j<2 && same;++j)same=terrain.geometry.origin_xz[j]==geometry.origin_xz[j];
    if(!same && !flat_terrain_configure(terrain,geometry,*world.scratch,world.instruction_limit)){world.dependency=FlatCoverDependency::native_extent;return false;}
    if(!same)++world.rebindings;
    for(unsigned j=0;j<2;++j){world.lower_cell[j]=low[j];world.upper_cell[j]=high[j];}
    world.dependency=FlatCoverDependency::none;return true;
}
//Stable44-byte replay encoding. Padding is not serialized. Revision1 names
//this fixed-grid tile derivation; changing it requires a new replay revision.
inline void flat_infinite_encoding_store(const FlatInfiniteEncoding& e,unsigned char* output){
    __builtin_memset(output,0,44);unsigned revision=1;__builtin_memcpy(output,&revision,4);__builtin_memcpy(output+4,e.grid_anchor_xz,8);
    __builtin_memcpy(output+12,&e.cell_size,4);__builtin_memcpy(output+16,&e.height_quantum,4);__builtin_memcpy(output+20,&e.tile_cells_x,4);__builtin_memcpy(output+24,&e.tile_cells_z,4);__builtin_memcpy(output+28,&e.border_cells,4);output[32]=e.block_shift;
}
inline bool flat_infinite_encoding_load(const unsigned char* input,unsigned bytes,FlatInfiniteEncoding& e){
    if(!input || bytes!=44)return false;unsigned revision;__builtin_memcpy(&revision,input,4);if(revision!=1)return false;
    for(unsigned j=33;j<44;++j)if(input[j])return false;FlatInfiniteEncoding value{};__builtin_memcpy(value.grid_anchor_xz,input+4,8);__builtin_memcpy(&value.cell_size,input+12,4);__builtin_memcpy(&value.height_quantum,input+16,4);__builtin_memcpy(&value.tile_cells_x,input+20,4);__builtin_memcpy(&value.tile_cells_z,input+24,4);__builtin_memcpy(&value.border_cells,input+28,4);value.block_shift=input[32];e=value;return true;
}
}
