#pragma once
#include "aircraft_auxiliary.h"
namespace wt_sensor {
enum class RadarAircraftSensorKind:unsigned {radar,rwr,mlws,lws,lds};
struct RadarSensorEmitterRow {
    int source_class;unsigned bands;float power34,attenuation38;
};
struct RadarAircraftSensorSource {
    RadarAircraftSensorKind kind;bool bound;
    //14413ac20 and1436977b0 loaders emit only classes0..7. Set only for
    //descriptors bound to these current original loaders, never arbitrary rows.
    bool native_class_domain_verified;
    //Current radar interface state85a8/ac/b0/b4/b8/bc, with actual loaded rows.
    unsigned char enabled85a8;int transceiver85ac,scan85b0,signal85b4,illumination85b8,secondary85bc;
    const RadarSensorEmitterRow* transceivers;unsigned transceiver_count;
    const RadarSensorEmitterRow* illuminators;unsigned illuminator_count;
    //Current LDS interface34/64/68 and properties10/4b8.
    unsigned char disabled34,active64;float duration68;unsigned lds_bands;float lds_power;
    unsigned lds_primary_mask,lds_secondary_mask;bool lds_globals_bound;
};
//143705200. Sign-bit XOR preserves negative zero/NaN payloads as the native leaf.
inline void radar_sensor_zero_signature(const CandidateSignatureRequest& q,Record& out){
    out=Record{};for(unsigned j=0;j<3;++j){unsigned bits;__builtin_memcpy(&bits,q.incoming+j,4);
        aircraft_source_store_word(out,4+4*j,bits^0x80000000u);}
}
inline bool radar_sensor_row(const RadarSensorEmitterRow* rows,unsigned count,int index,
        const RadarSensorEmitterRow*& out){
    if(index<0){out=nullptr;return true;}if(!rows || unsigned(index)>=count)return false;
    out=rows+index;return true;
}
//1436aaa80..1436aab38. The first eligible row wins; this is not a maximum across rows.
inline bool radar_sensor_maximum(void* pointer,unsigned family,unsigned mask,float,float& out){
    const auto& s=*static_cast<const RadarAircraftSensorSource*>(pointer);if(!s.bound)return false;
    if(s.kind==RadarAircraftSensorKind::rwr || s.kind==RadarAircraftSensorKind::mlws || s.kind==RadarAircraftSensorKind::lws){out=0.f;return true;} //1404994c0
    if(s.kind==RadarAircraftSensorKind::lds){
        out=0.f;if(family!=4 || s.disabled34 || !(s.lds_bands&mask))return true;
        if(!s.lds_globals_bound)return false;
        if(((s.lds_primary_mask&mask)!=0 && s.active64!=0) ||
           ((s.lds_secondary_mask&mask)!=0 && s.duration68>1.1920928955078125e-7f))out=s.lds_power; //1472a929c bits34000000
        return true;
    }
    if(family!=2 && s.native_class_domain_verified){out=0.f;return true;}
    int wanted=family==2?1:-1;const RadarSensorEmitterRow* row=nullptr;
    if(s.enabled85a8==1 && s.transceiver85ac>=0 && s.scan85b0>=0 && s.signal85b4>=0){
        if(!radar_sensor_row(s.transceivers,s.transceiver_count,s.transceiver85ac,row))return false;
        if(row->source_class==wanted && (row->bands&mask)){out=row->power34*row->attenuation38;return true;}
    }
    if(!radar_sensor_row(s.illuminators,s.illuminator_count,s.illumination85b8,row))return false;
    if(row && row->source_class==wanted && (row->bands&mask)){out=row->power34*row->attenuation38;return true;}
    if(!radar_sensor_row(s.illuminators,s.illuminator_count,s.secondary85bc,row))return false;
    out=row && row->source_class==wanted && (row->bands&mask)?row->power34*row->attenuation38:0.f;return true;
}
//Only binary-proven zero-strength arms are closed here. Active radar/laser
//emission remains a dependency rather than receiving an invented zero return.
inline bool radar_sensor_signature(void* pointer,CandidateSignatureRequest& q,Record& out){
    const auto& s=*static_cast<const RadarAircraftSensorSource*>(pointer);if(!s.bound)return false;
    if(s.kind==RadarAircraftSensorKind::rwr || s.kind==RadarAircraftSensorKind::mlws || s.kind==RadarAircraftSensorKind::lws){radar_sensor_zero_signature(q,out);return true;}
    if(s.kind==RadarAircraftSensorKind::lds){
        if(q.family!=4 || s.disabled34 || !(s.lds_bands&q.mask)){radar_sensor_zero_signature(q,out);return true;}
        return false; //14405adb0 active beam/spot requires its actual state and poses.
    }
    //1436ab19b..1a1 chooses wanted class−1 for every family except2. Current
    //loaded modes are0..7; all three source masks becomezero and1436ab2f6
    //returns. This does not change initialized/active sensor state or warnings.
    if(q.family!=2 && s.native_class_domain_verified){radar_sensor_zero_signature(q,out);return true;}
    //1436ab1ab..1436ab2f6: no enabled transceiver and no illumination indices.
    //Other band-miss cases need the actual current global mode masks as well.
    if((s.enabled85a8!=1 || s.transceiver85ac<0 || s.scan85b0<0 || s.signal85b4<0) &&
       s.illumination85b8<0 && s.secondary85bc<0){radar_sensor_zero_signature(q,out);return true;}
    return false;
}
inline AircraftAuxiliarySource radar_sensor_source_interface(RadarAircraftSensorSource& source){
    return {&source,radar_sensor_signature,radar_sensor_maximum};
}
}
