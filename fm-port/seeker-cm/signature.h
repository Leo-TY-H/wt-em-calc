#pragma once
// Game 2.61.0.69, 0x1438824a0 and 0x143881b20. See specs/countermeasures.md.
// Loaded-property boundary: this is not a DataBlock loader or a whole seeker.
namespace wt_sensor {
using u32 = unsigned int;
static_assert(sizeof(u32) == 4 && sizeof(float) == 4, "32-bit ABI required");
struct Query {
    u32 family, mask, include_own;
    float age, source_scale, radius;
    float incoming[3], geometry[2], velocity[3];
    u32 visual_mask, infrared_mask, radar_mask, thermal_enabled;
    float visual_emission, infrared_emission;
    float radar_positive, radar_side, radar_negative, cloud_cap, doppler_multiplier;
};
static_assert(sizeof(Query) == 100, "Query wire ABI");
struct Record { unsigned char bytes[60]; };
enum Result : u32 { ok = 0, invalid = 1, thermal_dependency = 2 };
// properties: exactly the native 0x348-byte loaded signature property prefix.
// All inputs finite; MXCSR round-to-nearest, gradual underflow. Error leaves out unchanged.
// thermal_enabled != 0 is rejected when an IR additional-source query needs it.
Result signature(const unsigned char* properties, const Query& query, Record& out);
struct ThermalSettings;
struct ThermalRow;
Result signature_thermal_sse(const unsigned char*, const Query&, const ThermalSettings&,
                             const ThermalRow*, unsigned, Record&);
Result signature_thermal_avx(const unsigned char*, const Query&, const ThermalSettings&,
                             const ThermalRow*, unsigned, Record&);
}

extern "C" {
unsigned char* wt_signature_properties();
wt_sensor::Query* wt_signature_query();
wt_sensor::Record* wt_signature_record();
unsigned int wt_signature_evaluate();
}
