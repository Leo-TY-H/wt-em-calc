#pragma once
#include "radar_frame.h"
#include "radar_observation_gates.h"
#include "signature.h"
namespace wt_sensor {
struct RadarReturn {float values[12];int source_tag;};
struct RadarReturnVisibility {unsigned char valid,clear,reserved[2];float weight;};
struct RadarReturnControls {float distance[3],doppler[3],angular[2];bool use_reference;};
struct RadarReturnSettings {bool doppler_width,fused;unsigned char angular_alias;float alias_multiplier,alias_minimum;};
enum class RadarReturnStatus {accepted,rejected,dependency};
inline float radar_return_float(const unsigned char* p,unsigned at){float x;__builtin_memcpy(&x,p+at,4);return x;}
inline unsigned radar_return_word(const unsigned char* p,unsigned at){unsigned x;__builtin_memcpy(&x,p+at,4);return x;}
// Current 14413de20 inverse-rotation construction, including its zero-quaternion
// identity branch. Axes contain the receiver LOS then transmitter Y and Z axes.
inline void radar_signature_incoming(const float* q,const float* axes,float* incoming){
    float x=q[0],y=q[1],z=q[2],w=q[3],xx=1.f,yy=1.f,zz=1.f,xy=0.f,xz=0.f,yx=0.f,yz=0.f,zx=0.f,zy=0.f;
    if(x!=0.f || y!=0.f || z!=0.f || w!=0.f){
        float ww=w*w,negative=-w,t=x*x+ww;xx=(t+t)+(-1.f);
        xy=x*y-z*negative;xy=xy+xy;xz=x*z+y*negative;xz=xz+xz;
        yx=z*negative+x*y;yx=yx+yx;t=y*y+ww;yy=(t+t)+(-1.f);
        yz=y*z-negative*x;yz=yz+yz;zx=x*z-y*negative;zx=zx+zx;
        zy=negative*x+y*z;zy=zy+zy;t=z*z+ww;zz=(t+t)+(-1.f);
    }
    for(unsigned j=0;j<3;++j){const float* a=axes+3*j;
        incoming[3*j]=xy*(-a[1])-(xx*a[0]+xz*a[2]);
        incoming[3*j+1]=yy*(-a[1])-(yx*a[0]+yz*a[2]);
        incoming[3*j+2]=(-a[1])*zy-(a[0]*zx+a[2]*zz);
    }
    for(unsigned j=9;j<12;++j)incoming[j]=0.f;
}
inline void radar_return_world_direction(const float* q,float* values){
    float x=q[0],y=q[1],z=q[2],w=q[3],a=values[3],b=values[4],c=values[5];
    float twoz=z+z,yw=(y+y)*w,xw=(x+x)*w,ww=(w*w+w*w)+(-1.f),xy=(x+x)*y;
    float oz=(((z*z+z*z)+ww)*c+(twoz*y+xw)*b)+(twoz*x-yw)*a;
    float oy=((twoz*y-xw)*c+(twoz*w+xy)*a)+((y*y+y*y)+ww)*b;
    float ox=((yw+twoz*x)*c+(xy-twoz*w)*b)+((x*x+x*x)+ww)*a;
    values[3]=ox;values[4]=oy;values[5]=oz;
}
// Current angle-finder alias branch 14413f7a4..14413faae. Receiver is the native
// column-major 3x4 frame, without assuming an orthonormal or identity matrix.
inline bool radar_return_alias(const unsigned char* mode,const float* r,const RadarReturnSettings& settings,float* out){
    if(settings.angular_alias!=1)return true;
    float width0=smax(radar_return_float(mode,0x5c)*settings.alias_multiplier,settings.alias_minimum);
    float width1=smax(settings.alias_multiplier*radar_return_float(mode,0x74),settings.alias_minimum);
    float a=r[0],b=r[1],c=r[2],d=r[3],e=r[4],f=r[5],g=r[6],h=r[7],i=r[8];
    float inverse=1.f/(((c*d*h+f*b*g)+e*a*i)-((c*e*g+d*b*i)+h*f*a));
    float z=(((e*a-d*b)*out[5]+(f*b-c*e)*out[3])+(c*d-f*a)*out[4])*inverse;
    float y=(((g*b-h*a)*out[5]+(c*h-b*i)*out[3])+(i*a-c*g)*out[4])*inverse;
    float signal=out[0],periodz=width0*signal,periody=width1*signal;
    if(!(periodz<magnitude(z) || periody<magnitude(y)))return true;
    if(!radar_fmod(z,periodz,z) || !radar_fmod(y,periody,y))return false;
    float forward=__builtin_sqrtf(smax(0.f,signal*signal-(z*z+y*y)));
    out[3]=(g*z+d*y)+a*forward;out[4]=(h*z+e*y)+b*forward;out[5]=(i*z+f*y)+c*forward;return true;
}
// Numerical return pipeline of 14413de20 after source availability, bounds,
// water clipping and current source pose have produced its two native 0xd8
// finite-frame packets. These packets are required inputs, never synthesized
// from an ideal target point. Services::signature receives the native request;
// Services::visibility must execute the scene/cache/attenuation branch if the
// supplied persistent visibility record is invalid. Missing producers return
// dependency. Native rejection preserves the already accumulated output.
template<class Services> inline RadarReturnStatus radar_observe_return(const unsigned char* mode,
        const RadarGateProperties& gates,const unsigned char* old_query,const unsigned char* new_query,
        const unsigned* masks,unsigned mask_count,float source_multiplier,const RadarReturnControls& controls,
        const RadarReturnSettings& settings,RadarReturnVisibility& visibility,RadarReturn& output,Services& services){
    RadarReturn out{};out.source_tag=-1;float old_frame[24]{},frame[24]{};
    if(!radar_finite_frame(mode,old_query,old_frame,settings.doppler_width,settings.fused) ||
       !radar_finite_frame(mode,new_query,frame,settings.doppler_width,settings.fused)){output=out;return RadarReturnStatus::rejected;}
    float q[4],new_values[54];__builtin_memcpy(new_values,new_query,216);__builtin_memcpy(q,new_query+0x94,16);
    float axes[9]={frame[3],frame[4],frame[5],new_values[3],new_values[4],new_values[5],new_values[6],new_values[7],new_values[8]},incoming[12];
    radar_signature_incoming(q,axes,incoming);float strongest=0.f,threshold=radar_return_float(mode,0x88);
    for(unsigned j=0;j<mask_count;++j){
        Record raw;if(!services.signature(masks[j],smax(frame[0],old_frame[0]),incoming,frame+16,frame[11],raw))return RadarReturnStatus::dependency;
        float signature[13];__builtin_memcpy(signature,raw.bytes,52);
        float base=(signature[0]*source_multiplier)*smax(frame[1],old_frame[1]),strength=base;
        for(unsigned bit=0;bit<32;++bit)if(masks[j]&(unsigned(1)<<bit))strength=strength*radar_return_float(mode,0x8c+4*bit);
        if(!(threshold<=strength))continue;
        RadarGateSignal signal{};signal.distance={signature[7]+old_frame[11],signature[7]+frame[11],gates.distance.signal_width_min+signature[8],controls.distance[0],controls.distance[1],controls.distance[2]};
        if(gates.distance.present==1){
            if(signal.distance.start<0.f)signal.distance.start=signal.distance.start+__builtin_ceilf((-signal.distance.start)/gates.distance.period)*gates.distance.period;
            if(signal.distance.end<0.f)signal.distance.end=signal.distance.end+__builtin_ceilf((-signal.distance.end)/gates.distance.period)*gates.distance.period;
        }
        signal.doppler={signature[11]+old_frame[19],signature[11]+frame[19],(smax(frame[20],old_frame[20])+signature[12])+gates.doppler.signal_width_min,controls.doppler[0],controls.doppler[1],controls.doppler[2]};
        signal.start_angles[0]=old_frame[15];signal.start_angles[1]=old_frame[14];signal.end_angles[0]=frame[15];signal.end_angles[1]=frame[14];
        signal.angular_width[0]=frame[12]*frame[18];signal.angular_width[1]=frame[12]*frame[17];signal.angular_window[0]=controls.angular[0];signal.angular_window[1]=controls.angular[1];
        signal.main_beam_speed=frame[5]*new_values[30]+(new_values[29]*frame[4]+frame[3]*new_values[28]);signal.elevation_sine=frame[4];signal.use_reference=controls.use_reference;
        RadarGateResult response;auto status=radar_return_gates(gates,signal,response);
        if(status==RadarGateStatus::math_dependency)return RadarReturnStatus::dependency;
        if(status==RadarGateStatus::rejected){output=out;return RadarReturnStatus::rejected;}
        float weight=strength*response.gain;out.values[0]=out.values[0]+weight;out.values[1]=base*response.reference_gain+out.values[1];out.values[2]=smax(old_frame[2],frame[2])*weight+out.values[2];
        for(unsigned axis=0;axis<3;++axis)out.values[3+axis]=signature[1+axis]*weight+out.values[3+axis];
        float beam_weight=frame[12]*weight;out.values[6]=beam_weight*signature[10]+out.values[6];out.values[7]=signature[9]*beam_weight+out.values[7];
        out.values[8]=response.distance*weight+out.values[8];out.values[9]=signal.distance.width*weight+out.values[9];out.values[10]=response.doppler*weight+out.values[10];out.values[11]=signal.doppler.width*weight+out.values[11];
        if(strongest<weight){__builtin_memcpy(&out.source_tag,raw.bytes+56,4);strongest=weight;}
    }
    radar_return_world_direction(q,out.values);
    if(!(threshold<=out.values[0])){output=out;return RadarReturnStatus::rejected;}
    if(!radar_return_alias(mode,new_values+16,settings,out.values))return RadarReturnStatus::dependency;
    RadarReturnVisibility seen=visibility;if(!seen.valid && !services.visibility(old_query,new_query,frame,seen))return RadarReturnStatus::dependency;
    if(!seen.clear){out.values[0]=out.values[1]=0.f;visibility=seen;output=out;return RadarReturnStatus::rejected;}
    if(seen.weight<1.f){for(unsigned k=0;k<12;++k)if(k!=2)out.values[k]=out.values[k]*seen.weight;}
    visibility=seen;output=out;return out.values[0]<threshold?RadarReturnStatus::rejected:RadarReturnStatus::accepted;
}
}
