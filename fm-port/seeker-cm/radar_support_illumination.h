#pragma once
#include "radar_manager_phase.h"
namespace wt_sensor {
struct RadarIllumination {unsigned char available,reserved[3];float frame[12],velocity[3];};
static_assert(sizeof(RadarIllumination)==64,"1455218d0 source frame");
struct RadarIlluminationPolicy {unsigned reconnect;unsigned char inertial_navigation,datalink,source_tag;};
// Leaf143666830..143666954: the provider record is either a position/velocity
// sample or direction/direction-rate sample. maximum_lag is global147b24688.
inline void radar_provider_direction(const float* provider_position,float now,const IrWorldDesignation& record,
        float maximum_lag,float* direction){
    const unsigned char* p=record.bytes;float time=radar_property_float(p,0x14),lag=smin(smax(now-time,-maximum_lag),maximum_lag);
    if(p[0x10]==1){float reference[3];if(p[2])__builtin_memcpy(reference,p+4,12);else __builtin_memcpy(reference,provider_position,12);
        for(unsigned j=0;j<3;++j)direction[j]=(radar_property_float(p,0x18+j*4)-reference[j])+radar_property_float(p,0x34+j*4)*lag;
    }else for(unsigned j=0;j<3;++j)direction[j]=radar_property_float(p,0x34+j*4)*lag+radar_property_float(p,0x24+j*4);
    float length=__builtin_sqrtf((direction[2]*direction[2]+direction[1]*direction[1])+direction[0]*direction[0]),inverse=length>4.e-19f?1.f/length:0.f;
    for(unsigned j=0;j<3;++j)direction[j]=direction[j]*inverse;
}
inline int radar_illumination_record(const RadarIlluminationPolicy& p,const IrWorldDesignation* records,unsigned count,bool prelaunch){
    unsigned char tag=p.source_tag;if(p.reconnect&1)tag=0;if((p.inertial_navigation&p.datalink)==0)tag=0;
    for(unsigned j=0;j<count;++j){const unsigned char* row=records[j].bytes;bool selected;
        if(!prelaunch)selected=tag?row[0x48]==1 && row[0x4a]==tag:row[0x48]!=0;
        else if(!tag)selected=row[0x48]!=0 || (row[0]!=0xff && row[0x49]!=0);
        else selected=(row[0x48]!=0 || (row[0]!=0xff && row[0x49]==1)) && row[0x4a]==tag;
        if(selected)return int(j);
    }
    return -1;
}
inline void radar_illumination_axes(const float* direction,float* frame){
    float x=direction[0],y=direction[1],z=direction[2],length=__builtin_sqrtf(x*x+z*z),sx=0.f,sz=1.f;
    if(length>1.e-9f){float inverse=1.f/length;sx=(-z)*inverse;sz=inverse*x;}
    frame[0]=x;frame[1]=y;frame[2]=z;frame[6]=sx;frame[7]=0.f;frame[8]=sz;
    frame[3]=(-y)*sz;frame[4]=x*sz-z*sx;frame[5]=sx*y;
}
// 1455218d0. Services::provider_available is the original launcher vtable+40
// availability result. Missing world implementation must fail the service;
// a correctly evaluated absent launcher instead produces native available=0.
// Services::corrected_direction performs143666830 then14067de90, retaining
// their provider-frame and beam-controller mutations. Services::position and
// velocity expose vtable+68/+80 with the native double-to-float conversion.
template<class Services> inline bool radar_illumination_frame(const RadarIlluminationPolicy& policy,
        const IrWorldDesignation* records,unsigned count,bool prelaunch,float now,RadarIllumination& output,Services& services){
    if(count && !records)return false;bool provider=false;if(!services.provider_available(provider))return false;
    RadarIllumination out=output;int index=provider?radar_illumination_record(policy,records,count,prelaunch):-1;
    if(index<0){out.available=0;for(float& v:out.frame)v=0.f;out.frame[0]=out.frame[4]=out.frame[8]=1.f;for(float& v:out.velocity)v=0.f;output=out;return true;}
    const auto& record=records[index];float direction[3];
    if(!services.corrected_direction(record,now,direction))return false;out.available=1;radar_illumination_axes(direction,out.frame);
    if(record.bytes[2]==1)__builtin_memcpy(out.frame+9,record.bytes+4,12);else if(!services.position(out.frame+9))return false;
    if(!services.velocity(out.velocity))return false;output=out;return true;
}
// Active radar's own source setup in1455221b0/145524c20. The native branches
// explicitly provide this source only when parent radar semiActive byte is0.
inline RadarIllumination radar_own_illumination(const RadarBodyFrame& body,const RadarTrackingState& state){
    RadarIllumination out{};out.available=1;float direction[3];optical_boresight(body.quaternion,state.shared.angles,direction);radar_illumination_axes(direction,out.frame);
    for(unsigned j=0;j<3;++j){out.frame[9+j]=body.position[j];out.velocity[j]=body.velocity[j];}return out;
}
}
