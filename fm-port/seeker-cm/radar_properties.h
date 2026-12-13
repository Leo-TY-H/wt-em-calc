#pragma once
#include "radar_support.h"
namespace wt_sensor {
inline float radar_property_float(const unsigned char* p,unsigned offset){float value;__builtin_memcpy(&value,p+offset,4);return value;}
inline unsigned radar_property_word(const unsigned char* p,unsigned offset){unsigned value;__builtin_memcpy(&value,p+offset,4);return value;}
struct RadarSeekerProperties {
    unsigned family,mode_count;unsigned char semi_active,aircraft_as_target,ground_as_target,use_target_id;
    float target_radius_squared,target_size_to_beam_max,search_cosine_square,range_search_half,closure_search_half;
    float scan_half_sector,scan_period,prolongation,reset_time;
    unsigned char mandatory_designation;unsigned short designation_mask;
    RadarDesignationProperties channels[2];
    const unsigned char* mode_image[2];
};
// Exact view of current 0x408 loaded property prefix from 144154510. This is
// not a substitute for its loader: images must be produced from current data.
inline bool radar_properties_view(const unsigned char* image,unsigned size,RadarSeekerProperties& output){
    if(!image || size<0x408)return false;
    unsigned count=radar_property_word(image,0x10);if(!count || count>2)return false;
    RadarSeekerProperties p{};p.family=radar_property_word(image,0);p.mode_count=count;
    p.semi_active=image[4];p.aircraft_as_target=image[5];p.ground_as_target=image[6];
    p.target_radius_squared=radar_property_float(image,8);p.target_size_to_beam_max=radar_property_float(image,12);
    p.search_cosine_square=radar_property_float(image,0x398);p.range_search_half=radar_property_float(image,0x39c);p.closure_search_half=radar_property_float(image,0x3a0);
    p.scan_half_sector=radar_property_float(image,0x3d0);p.scan_period=radar_property_float(image,0x3d4);
    p.use_target_id=image[0x3d8];p.mandatory_designation=image[0x3d9];__builtin_memcpy(&p.designation_mask,image+0x3da,2);
    p.prolongation=radar_property_float(image,0x400);p.reset_time=radar_property_float(image,0x404);
    for(unsigned mode=0;mode<count;++mode){
        auto& d=p.channels[mode];__builtin_memcpy(&d.tracking.shared,image+0x3dc,36);
        d.use_target_id=p.use_target_id;d.doppler_to_distance=radar_property_float(image,mode*0x1c0+0x1c0);
        p.mode_image[mode]=image+mode*0x1c0+0x14;
        for(unsigned j=0;j<2;++j){
            auto& a=j?d.tracking.doppler:d.tracking.distance;
            unsigned at=mode*0x1c0+(j?0x18c:0x168),coeff=j?0x3bc:0x3a8;
            a.present=image[at];a.minimum=radar_property_float(image,at+4);a.maximum=radar_property_float(image,at+12);
            a.width=radar_property_float(image,at+20);a.unambiguous=radar_property_float(image,at+8);a.signal_width_min=radar_property_float(image,at+16);
            a.alpha=radar_property_float(image,coeff);a.beta=radar_property_float(image,coeff+4);
            a.limit[0]=radar_property_float(image,coeff+8);a.limit[1]=radar_property_float(image,coeff+12);a.limit_timeout=radar_property_float(image,coeff+16);
        }
    }
    output=p;return true;
}
}
