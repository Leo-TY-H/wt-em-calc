#pragma once
#include "radar_observation_world.h"
namespace wt_sensor {
struct RadarSourcePose {float position[3],quaternion[4],velocity[3];};
struct RadarSourceBounds {float low[3],high[3];};
struct RadarSourceSettings {float sensitivity_multiplier,cross_section[5],tree_attenuation[5];RadarReturnSettings numerical;};
using RadarSourceSignatureRequest=CandidateSignatureRequest;
template<class Source> struct RadarSourceReturnBridge {
    Source& source;unsigned family;float old_time,time,tree_attenuation;
    bool signature(unsigned mask,float scale,const float* incoming,float* projected,float range,Record& out){
        RadarSourceSignatureRequest q{};q.family=family;q.mask=mask;q.source_scale=scale;__builtin_memcpy(q.incoming,incoming,48);__builtin_memcpy(q.projected,projected,16);q.cosine=-1.f;q.distance=range;q.start=old_time;q.end=time;
        if(!source.signature(q,out))return false;__builtin_memcpy(projected,q.projected,16);return true;
    }
    bool visibility(const unsigned char* old_query,const unsigned char* new_query,const float* frame,RadarReturnVisibility& seen){return source.visibility(old_query,new_query,frame,tree_attenuation,time,seen);}
};
// Geometry/availability front half14413de20..14413e83e. Source services bind
// actual native virtual+8/+38/+50/+60/+68 and terrain14348cf60 semantics.
// Successful no-water is has_water=false; an unbound world producer is false.
// The two source poses retain original call order (current before bounds-size,
// historical after bounds-size). No target point or signature is fabricated.
template<class Source> inline RadarReturnStatus radar_source_return(const RadarObservationPacket& packet,
        const RadarSourceSettings& settings,RadarReturnVisibility& visibility,RadarReturn& output,Source& source){
    unsigned family=radar_property_word(packet.mode,0x124);if(family!=1 && family!=2)return RadarReturnStatus::dependency;
    RadarReturn empty{};empty.source_tag=-1;unsigned mask=0;for(unsigned j=0;j<packet.mask_count;++j)mask|=packet.masks[j];
    float availability;if(!source.availability(family,mask,1.f,availability))return RadarReturnStatus::dependency;
    if(availability<1.e-6f){output=empty;return RadarReturnStatus::rejected;}
    RadarSourceBounds bounds;if(!source.part_bounds(packet.part,bounds))return RadarReturnStatus::dependency;
    float center[3];for(unsigned j=0;j<3;++j)center[j]=(bounds.high[j]+bounds.low[j])*.5f;
    RadarSourcePose current;if(!source.pose(packet.samples->time,current))return RadarReturnStatus::dependency;
    float x=current.quaternion[0],y=current.quaternion[1],z=current.quaternion[2],w=current.quaternion[3];
    float twoz=z+z,yw=(w+w)*y,xw=w*(x+x),ww=(w*w+w*w)+(-1.f),xy=(x+x)*y;
    float world[3];world[2]=(((xw+y*twoz)*center[1]+current.position[2])+(twoz*x-yw)*center[0])+((z*z+z*z)+ww)*center[2];
    world[1]=(((twoz*w+xy)*center[0]+current.position[1])+(y*twoz-xw)*center[2])+((y*y+y*y)+ww)*center[1];
    world[0]=(((yw+twoz*x)*center[2]+(xy-twoz*w)*center[1])+current.position[0])+((x*x+x*x)+ww)*center[0];
    bool has_water;float water=0.f;if(!source.water_height(world,has_water,water))return RadarReturnStatus::dependency;
    if(has_water && world[1]<water){
        float ww2=w*w+w*w,yy=((-1.f)+ww2)+y*y;yy=yy+y*y;
        float side=(w*z+y*x)*(bounds.high[0]-bounds.low[0])+(y*z-w*x)*(bounds.high[2]-bounds.low[2]);
        float vertical=magnitude(((side+side)+(bounds.high[1]-bounds.low[1])*yy)*.5f),top=vertical+world[1],bottom=smax(world[1]-vertical,water);
        if(top<bottom){output=empty;return RadarReturnStatus::rejected;}
        world[1]=(bottom+top)*.5f;float dx=world[0]-current.position[0],dy=world[1]-current.position[1],dz=world[2]-current.position[2];
        float xz=(x+x)*z,negative=-2.f*w,yz=(y+y)*z,xy2=(y+y)*x;
        float zz=((z*z+z*z)+(-1.f))+ww2,xx=((x*x+x*x)+(-1.f))+ww2;
        center[2]=(zz*dz+(xz-negative*y)*dx)+(negative*x+yz)*dy;
        center[1]=((yz-negative*x)*dz+(negative*z+xy2)*dx)+yy*dy;
        center[0]=((negative*y+xz)*dz+xx*dx)+(xy2-negative*z)*dy;
    }
    float surface;if(!source.surface_height(surface))return RadarReturnStatus::dependency;
    RadarSourceBounds extent_bounds;if(!source.extent_bounds(extent_bounds))return RadarReturnStatus::dependency;
    float extent[3];for(unsigned j=0;j<3;++j)extent[j]=extent_bounds.high[j]-extent_bounds.low[j];
    RadarSourcePose previous;if(!source.pose(packet.samples->old_time,previous))return RadarReturnStatus::dependency;
    unsigned char old_query[216]{},new_query[216]{};
    auto make=[&](unsigned char* out,const RadarSourcePose& pose,const float* transmitter,const float* receiver){
        float values[54]{};__builtin_memcpy(values,transmitter,64);__builtin_memcpy(values+16,receiver,64);__builtin_memcpy(values+34,pose.position,12);__builtin_memcpy(values+37,pose.quaternion,16);__builtin_memcpy(values+41,center,12);__builtin_memcpy(values+44,extent,12);__builtin_memcpy(values+47,pose.velocity,12);
        values[50]=surface;values[52]=availability;values[53]=settings.sensitivity_multiplier*radar_property_float(packet.mode,0x88);__builtin_memcpy(out,values,216);out[0xcc]=packet.sidelobes;out[0xcd]=packet.multipath;
    };
    make(old_query,previous,packet.samples->old_transmitter,packet.samples->old_receiver);make(new_query,current,packet.samples->new_transmitter,packet.samples->new_receiver);
    unsigned frequency=radar_property_word(packet.mode,0x12c);float cross_section=1.f,tree=-1.f;if(frequency<5){cross_section=settings.cross_section[frequency];tree=settings.tree_attenuation[frequency];}
    RadarSourceReturnBridge<Source> bridge{source,family,packet.samples->old_time,packet.samples->time,tree};
    return radar_observe_return(packet.mode,*packet.gates,old_query,new_query,packet.masks,packet.mask_count,cross_section,packet.controls,settings.numerical,visibility,output,bridge);
}
}
