#pragma once
namespace wt_sensor {
struct RadarRayResult {unsigned char result;unsigned word0,word1;};
struct RadarRayCacheEntry {
    unsigned long long key;float time,direction[3],origin[3];
    unsigned char result,reserved[3];unsigned word0,word1;
};
static_assert(sizeof(RadarRayCacheEntry)==48,"14413ffb0 cache record");
struct RadarRayCacheSettings {float minimum_period,maximum_period,displacement_squared,direction_cosine;};
struct RadarRayCache {RadarRayCacheEntry* entries;unsigned count,capacity;RadarRayCacheSettings settings;};
enum class RadarRayStatus {ok,dependency};
// 14413ffb0..144140313. The caller owns storage, and supplies the actual
// 1413d97b0 scene ray through Ray::trace(result). A false service return means
// unavailable world data, never a clear line of sight. Native inline/heap
// container allocation is replaced by caller-owned storage; no entries evict.
template<class Ray> inline RadarRayStatus radar_cached_ray(RadarRayCache* cache,bool cache_enabled,
        bool has_target,unsigned source_id,unsigned target_id,float now,const float* origin,
        const float* direction,RadarRayResult& result,Ray& ray){
    if(!cache || !has_target || !cache_enabled)return ray.trace(result)?RadarRayStatus::ok:RadarRayStatus::dependency;
    unsigned long long key=(static_cast<unsigned long long>(source_id)<<32)|target_id;
    unsigned low=0,high=cache->count;
    while(low<high){unsigned middle=low+(high-low)/2;if(cache->entries[middle].key<key)low=middle+1;else high=middle;}
    bool inserted=low==cache->count || key<cache->entries[low].key;
    if(inserted && cache->count==cache->capacity)return RadarRayStatus::dependency;
    RadarRayCacheEntry entry=inserted?RadarRayCacheEntry{key,-1.f,{0,0,0},{0,0,0},0,{0,0,0},0,0}:cache->entries[low];
    const auto& p=cache->settings;bool refresh=entry.time<0.f;
    if(!refresh && !(p.minimum_period+entry.time>now)){
        refresh=!(entry.time+p.maximum_period>now);
        if(!refresh){float dx=origin[0]-entry.origin[0],dy=origin[1]-entry.origin[1],dz=origin[2]-entry.origin[2];
            refresh=(dz*dz+dy*dy)+dx*dx>=p.displacement_squared;
        }
        if(!refresh){float dot=entry.direction[2]*direction[2]+(entry.direction[1]*direction[1]+entry.direction[0]*direction[0]);
            // Native UCOMISS/JBE also refreshes for an unordered dot product.
            refresh=!(dot>p.direction_cosine);
        }
    }
    RadarRayResult out{entry.result,entry.word0,entry.word1};
    if(refresh){
        if(!ray.trace(out))return RadarRayStatus::dependency;
        entry.time=now;for(unsigned j=0;j<3;++j){entry.origin[j]=origin[j];entry.direction[j]=direction[j];}
        entry.result=out.result;entry.word0=out.word0;entry.word1=out.word1;
    }
    if(inserted){for(unsigned j=cache->count;j>low;--j)cache->entries[j]=cache->entries[j-1];++cache->count;}
    cache->entries[low]=entry;result=out;return RadarRayStatus::ok;
}
}
