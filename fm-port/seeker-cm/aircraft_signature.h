#pragma once
#include "engine_emission.h"
namespace wt_sensor {
struct AircraftEngine {
    EngineSignatureProperties properties;TurbineSignature turbine;
    float omega;bool afterburner;unsigned char nozzle_flag;
    float position[3],axis[3];const float (*nozzles)[3];unsigned nozzle_count;
};
struct AircraftSignatureState {
    float dimension_7330,dimension_7358;
    EngineSignatureEnvironment environment;
    const AircraftEngine* engines;unsigned engine_count,propeller_count;
};
struct AircraftSignatureGlobals {
    unsigned visual_mask,body_ir_mask,engine_ir_mask,afterburner_ir_mask,aim_ir_mask;
    unsigned body_radar_mask,propeller_radar_mask,remaining_radar_mask;
    float visual_scale,radar_scale,radar_exponent;
    float power_scale,thrust_scale,afterburner_scale,afterburner_aspect[3];
    float sea_temperature,temperature_scale,temperature_exponent;
    const ThermalRow* temperature_rows;unsigned temperature_row_count;
    bool fused;
};
struct AircraftSignatureQuery {
    unsigned family,mask;float scale,bounds[6],aspect[12];
    float incoming[3],origin[3],extents[3],look[3],cosine,distance;
};
struct AircraftSignatureRecord {
    float signal,direction[3],centroid[3],reserved_28,extents[3],reserved_44,doppler;
    unsigned mask,metadata;
};
static_assert(sizeof(AircraftSignatureRecord)==60,"Native signature record");
enum class AircraftSignatureResult {ok,power_domain,propeller_dependency};
inline float aircraft_aspect(float x,const float* a){
    if(x>0.f){if(x>=1.f)return a[0];return (a[0]-a[1])*x+a[1];}
    if(x<=-1.f)return a[2];if(x<0.f)return (x+1.f)*(a[1]-a[2])+a[2];return a[1];
}
inline void engine_location(const AircraftEngine& e,float* p){
    for(unsigned j=0;j<3;++j)p[j]=e.position[j];
    if(e.properties.kind<2 || e.nozzle_flag!=1 || !e.nozzle_count)return;
    for(unsigned j=0;j<3;++j)p[j]=0.f;
    for(unsigned i=0;i<e.nozzle_count;++i)for(unsigned j=0;j<3;++j)p[j]=p[j]+e.nozzles[i][j];
    float reciprocal=1.f/float(e.nozzle_count);for(unsigned j=0;j<3;++j)p[j]=p[j]*reciprocal;
}
// 14411c5e0..14411d7cb, complete non-propeller branches. The caller supplies the
// native bounding box, local query, aircraft aspect coefficients and current
// engine objects. Unit wrapper additions (weapons/attachments) remain separate.
// Dependencies leave output unchanged; no approximate propeller result is used.
inline AircraftSignatureResult aircraft_signature(const AircraftSignatureState& state,
        const AircraftSignatureGlobals& g,const AircraftSignatureQuery& q,AircraftSignatureRecord& output){
    if(q.family==1 && (q.mask&g.propeller_radar_mask) && state.propeller_count)return AircraftSignatureResult::propeller_dependency;
    AircraftSignatureRecord out{};
    for(unsigned j=0;j<3;++j){out.direction[j]=-q.incoming[j];out.centroid[j]=(q.bounds[j+3]+q.bounds[j])*.5f;out.extents[j]=q.extents[j];}
    if(q.family==3){if(q.mask&g.visual_mask){out.signal=(state.dimension_7358*g.visual_scale)*state.dimension_7330;out.mask=g.visual_mask;}}
    else if(q.family==6)out.signal=((state.dimension_7358*q.scale)*q.aspect[11])*state.dimension_7330;
    else if(q.family==1){
        out.mask=g.remaining_radar_mask&q.mask;
        if(q.mask&g.body_radar_mask){float power;
            if(!game_power(state.dimension_7358+state.dimension_7330,g.radar_exponent,power,g.fused))return AircraftSignatureResult::power_domain;
            out.signal=((g.radar_scale*q.scale)*power)*aircraft_aspect(q.incoming[0],q.aspect+7);out.mask|=g.body_radar_mask;
        }
        if(q.mask&g.propeller_radar_mask){out.signal=0.f*q.scale+out.signal;out.doppler=smax(0.f*0.f,0.f);out.mask|=g.propeller_radar_mask;}
    }else if(q.family==4){
        float observer[3];for(unsigned j=0;j<3;++j)observer[j]=q.incoming[j]*q.distance+q.origin[j];
        float cone=magnitude(q.cosine)*q.cosine,total=0.f,weighted[3]={0.f,0.f,0.f};
        for(unsigned pass=0;pass<2;++pass){
            unsigned mask=pass?g.afterburner_ir_mask:g.engine_ir_mask;if(!(q.mask&mask))continue;
            for(unsigned i=0;i<state.engine_count;++i){const auto& e=state.engines[i];float point[3],delta[3];engine_location(e,point);
                for(unsigned j=0;j<3;++j)delta[j]=point[j]-observer[j];
                float dot=q.look[2]*delta[2]+(q.look[1]*delta[1]+q.look[0]*delta[0]);
                float square=delta[2]*delta[2]+(delta[1]*delta[1]+delta[0]*delta[0]);
                if(magnitude(dot)*dot<square*cone)continue;
                float angle=(-e.axis[1])*q.incoming[1]-(e.axis[2]*q.incoming[2]+q.incoming[0]*e.axis[0]);
                float aspect=aircraft_aspect(angle,pass?g.afterburner_aspect:q.aspect+1);
                auto emission=engine_emission(e.properties,e.turbine,e.omega,e.afterburner,state.environment);
                float weight=pass?(aspect*emission.afterburner)*g.afterburner_scale:(g.thrust_scale*emission.thrust+g.power_scale*emission.power)*aspect;
                total=total+weight;for(unsigned j=0;j<3;++j)weighted[j]=weighted[j]+point[j]*weight;out.mask|=mask;
            }
            out.signal=total;
        }
        if(q.mask&g.body_ir_mask){
            float altitude=float(state.environment.altitude),h=smin(state.environment.altitude_limit,altitude);
            float polynomial=3.9730601514748866e-18f*h-5.711039686951899e-14f;
            polynomial=polynomial*h+2.1806899341836328e-10f;polynomial=polynomial*h-2.277120074722916e-5f;polynomial=polynomial*h+1.f;
            float factor=(state.environment.mach*state.environment.mach)*.17000000178813934f+1.f;
            float base=((factor*g.sea_temperature)*polynomial)*g.temperature_scale,power;
            if(!game_power(base,g.temperature_exponent,power,g.fused))return AircraftSignatureResult::power_domain;
            float curve=0.f;const auto* rows=g.temperature_rows;unsigned count=g.temperature_row_count;
            if(count){if(count==1 || altitude<=rows[0].height)curve=rows[0].multiplier;
                else if(altitude>=rows[count-1].height)curve=rows[count-1].multiplier;
                else{unsigned low=0,high=count;while(low<high){unsigned middle=(low+high)/2;if(altitude<=rows[middle].height)high=middle;else low=middle+1;}
                    float weight=(altitude-rows[low-1].height)*rows[low-1].inverse_spacing;curve=(rows[low].multiplier-rows[low-1].multiplier)*weight+rows[low-1].multiplier;}}
            float weight=(((q.aspect[0]*state.dimension_7358)*state.dimension_7330)*power)*curve;
            total=total+weight;out.signal=total;out.mask|=g.body_ir_mask;weight=weight*.5f;
            for(unsigned j=0;j<3;++j)weighted[j]=weighted[j]+(q.bounds[j+3]+q.bounds[j])*weight;
        }
        if(q.mask&g.aim_ir_mask){float inverse=magnitude(total)>4.e-19f?1.f/total:0.f,delta[3];
            for(unsigned j=0;j<3;++j){out.centroid[j]=weighted[j]*inverse;delta[j]=out.centroid[j]-observer[j];}
            float length=__builtin_sqrtf(delta[2]*delta[2]+(delta[1]*delta[1]+delta[0]*delta[0]));float norm=length>4.e-19f?1.f/length:0.f;
            for(unsigned j=0;j<3;++j)out.direction[j]=delta[j]*norm;
        }
    }
    output=out;return AircraftSignatureResult::ok;
}
}
