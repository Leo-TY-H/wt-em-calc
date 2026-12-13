#pragma once
#include "aircraft_signature.h"
namespace wt_sensor {
// 14411c0a0..14411c5dc, source maximum queried by radar range setup.
// This is a distinct game operation from the directional signature. In
// particular IR selects the largest component rather than adding components.
// Native MAXSS preserves the second operand on ties/unordered comparisons.
inline AircraftSignatureResult aircraft_max_signature(
        const AircraftSignatureState& state,const AircraftSignatureGlobals& g,
        unsigned family,unsigned mask,float scale,const float* aspect,float& output){
    float result=0.f;
    if(family==1){
        if((mask&g.propeller_radar_mask) && state.propeller_count)
            return AircraftSignatureResult::propeller_dependency;
        if(mask&g.body_radar_mask){
            float power;
            if(!game_power(state.dimension_7358+state.dimension_7330,g.radar_exponent,power,g.fused))
                return AircraftSignatureResult::power_domain;
            power=power*g.radar_scale;
            result=smax(smax(aspect[7],aspect[8]),aspect[9])*power;
        }
        result=result*scale;
    }else if(family==3){
        if(mask&g.visual_mask)result=(state.dimension_7358*g.visual_scale)*state.dimension_7330;
    }else if(family==6){
        result=((state.dimension_7358*scale)*aspect[11])*state.dimension_7330;
    }else if(family==4){
        if(mask&g.engine_ir_mask){
            float sum=0.f;
            for(unsigned j=0;j<state.engine_count;++j){const auto& e=state.engines[j];
                auto v=engine_emission(e.properties,e.turbine,e.omega,e.afterburner,state.environment);
                // 14411c21b..243: power contribution is added to the old
                // sum before the thrust contribution. Do not reassociate.
                sum=g.thrust_scale*v.thrust+(g.power_scale*v.power+sum);
            }
            result=smax(smax(smax(aspect[1],aspect[2]),aspect[3])*sum,0.f);
        }
        if(mask&g.afterburner_ir_mask){
            float sum=0.f;
            for(unsigned j=0;j<state.engine_count;++j){const auto& e=state.engines[j];
                auto v=engine_emission(e.properties,e.turbine,e.omega,e.afterburner,state.environment);
                sum=sum+g.afterburner_scale*v.afterburner;
            }
            float a=smax(smax(g.afterburner_aspect[0],g.afterburner_aspect[1]),g.afterburner_aspect[2]);
            result=smax(result,a*sum);
        }
        if(mask&g.body_ir_mask){
            float altitude=float(state.environment.altitude),h=smin(state.environment.altitude_limit,altitude);
            float polynomial=3.9730601514748866e-18f*h-5.711039686951899e-14f;
            polynomial=polynomial*h+2.1806899341836328e-10f;
            polynomial=polynomial*h-2.277120074722916e-5f;
            polynomial=polynomial*h+1.f;
            float factor=(state.environment.mach*state.environment.mach)*.17000000178813934f+1.f;
            float curve=0.f;const auto* rows=g.temperature_rows;unsigned count=g.temperature_row_count;
            if(count){
                if(count==1 || altitude<=rows[0].height)curve=rows[0].multiplier;
                else if(altitude>=rows[count-1].height)curve=rows[count-1].multiplier;
                else{unsigned low=0,high=count;
                    while(low<high){unsigned mid=(low+high)/2;if(altitude<=rows[mid].height)high=mid;else low=mid+1;}
                    float weight=(altitude-rows[low-1].height)*rows[low-1].inverse_spacing;
                    curve=(rows[low].multiplier-rows[low-1].multiplier)*weight+rows[low-1].multiplier;
                }
            }
            float power;
            if(!game_power(((factor*g.sea_temperature)*polynomial)*g.temperature_scale,g.temperature_exponent,power,g.fused))
                return AircraftSignatureResult::power_domain;
            float body=(((aspect[0]*state.dimension_7358)*state.dimension_7330)*power)*curve;
            result=smax(result,body);
        }
    }
    output=result;return AircraftSignatureResult::ok;
}
}
