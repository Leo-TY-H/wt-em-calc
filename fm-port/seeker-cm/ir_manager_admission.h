#pragma once
#include "ir_manager.h"
#include "seeker_filter.h"
#include "response_math.h"
#include "ir_manager_angular_math.h"
namespace wt_sensor {
// FlightProps+58: original sorted 12-byte rows and 108-byte coefficient rows.
struct IrLaunchTablePoint {float coordinate,inverse_interval;unsigned row;};
struct IrLaunchTables {const IrLaunchTablePoint* points;unsigned count;const float* coefficients;unsigned rows;};
struct IrLaunchEnvelope {float angle[2],range[2],single,secondary[2],additional;};
//145509e60..14550a591. Parameter order is the native four scalar arguments.
inline unsigned ir_launch_tables(const IrLaunchTables& table,float p0,float p1,float p2,float p3,
        IrLaunchEnvelope& result,bool& available){
    available=false;if(!table.count)return 0;
    if(!table.points || !table.coefficients)return 2;
    unsigned left=0,right=0;float fraction=0.f;
    if(table.count!=1 && p0>table.points[0].coordinate){
        if(p0>=table.points[table.count-1].coordinate)left=right=table.count-1;
        else {unsigned low=0,high=table.count;while(low<high){unsigned mid=(low+high)>>1;
                if(p0>table.points[mid].coordinate)low=mid+1;else high=mid;}
            right=high;left=right-1;fraction=(p0-table.points[left].coordinate)*table.points[left].inverse_interval;
        }
    }
    unsigned a=table.points[left].row,b=table.points[right].row;if(a>=table.rows || b>=table.rows)return 2;
    float c[27];for(unsigned j=0;j<27;++j){float value=table.coefficients[a*27+j];
        c[j]=left==right?value:(table.coefficients[b*27+j]-value)*fraction+value;}
    float cubic=(p3*p3)*p3;
    float shared=c[12]*p1;
    result.range[0]=(c[3]*p2+c[2]*cubic)+(c[1]*p3+c[0]);
    result.range[1]=((c[4]+shared)+(c[6]*cubic+c[5]*p3))+c[7]*p2;
    result.additional=((c[11]*p2+c[10]*cubic)+(c[9]*p3+c[8]))+shared;
    result.secondary[0]=(c[16]*p2+c[15]*cubic)+(c[14]*p3+c[13]);
    result.secondary[1]=c[21]*p1+((c[20]*p2+c[19]*cubic)+(c[18]*p3+c[17]));
    result.single=c[26]*p1+((c[25]*p2+cubic*c[24])+(c[23]*p3+c[22]));
    available=result.range[1]>result.range[0] && result.range[1]>0.f;return 0;
}
// Runtime atmosphere fields147b23d00 /147b23cf8, supplied from the current world.
// All remaining polynomial/scalar constants below are current executable data.
struct IrLaunchAtmosphere {float height_limit,temperature;};
inline unsigned ir_launch_envelope(const unsigned char* flight,const float* body,
        const unsigned char* aim,const IrLaunchTables& tables,const IrLaunchAtmosphere& atmosphere,
        IrLaunchEnvelope& result,bool& available){
    if(!flight || !body || !aim)return 2;
    float angle=image_float(flight,0x114);
    result.angle[0]=smin(angle,image_float(flight,0x50));
    result.angle[1]=smin(image_float(flight,0x54),angle);
    available=false;if(!aim[0x28] && !aim[0x34])return 0;
    float height=body[1],h=smin(atmosphere.height_limit,height);
    float polynomial=3.9730601514748866e-18f*h; //1472b72b8
    polynomial=(polynomial+-5.711039686951899e-14f)*h; //1472b72bc
    polynomial=(polynomial+2.1806899341836328e-10f)*h; //1472b72c0
    polynomial=(polynomial+-2.277120074722916e-05f)*h; //1472b72c4
    polynomial=(polynomial+1.f)*atmosphere.temperature;
    float root=__builtin_sqrtf(polynomial),scale=0.f;
    if(__builtin_fabsf(20.100000381469727f*root)>3.99999987306209e-19f)
        scale=.049751244485378265f/root; //1472b72c8/1472a9270/1472e7860
    float dx=image_float(aim,0x10),dy=image_float(aim,0x14),dz=image_float(aim,0x18);
    float own=((body[8]*dy+dx*body[7])+dz*body[9])*scale;
    float vertical=0.f,relative;
    if(aim[0x28]){relative=(-scale)*image_float(aim,0x30);vertical=dy*image_float(aim,0x2c);
        height=height+.5f*vertical; //146c7b504; do not substitute a geometric midpoint in another order.
    }else relative=scale*image_float(aim,0x38);
    return ir_launch_tables(tables,height,vertical,own,relative,result,available);
}
//14402ad70..14402adb6. warmup_activation is global147b29470, not a guessed option.
inline unsigned ir_launch_flags(const unsigned char* flight,unsigned char warmup_activation){
    unsigned flags=0;if(flight[0x80]==1)flags=unsigned(static_cast<unsigned char>(flight[0x81]&~warmup_activation))<<7;
    if(ir_manager_signed(image_word(flight,0x38))>0)flags+=0x200;
    if(flight[0x105]==1 && (flight[0x106]&0xe0))flags|=1;return flags;
}
// Last guided-channel admission at1414904be onward. Earlier user/envelope/bay
// gates and the following generic weapon_request remain separate native stages.
// A positive LOAL phase50 passes; this gate does not require a tracking lock.
inline bool ir_launch_phase_admitted(int phase,unsigned char operated,unsigned flags,
        unsigned owner16b0,bool requested){
    if(phase<=0x3f && operated!=1)return false;
    if((flags&0x6f) && !(owner16b0&4))return false;return requested;
}
//143666e90. The exact146c70e80 scalar is required only below native pi/2.
struct IrLaunchAngularMath {void* context;unsigned (*scalar146c70e80)(void*,float,float&);};
inline unsigned ir_launch_direction_admitted(const unsigned char* aim,const float* q,float azimuth,float elevation,
        const IrLaunchAngularMath& math,bool& admitted){
    if(!aim || !q)return 2;
    float x=q[0],y=q[1],z=q[2],w=q[3],dz=z+z,zx=x*dz,nw=-2.f*w;
    float ynw=y*nw,xnw=x*nw,zy=dz*y,znw=nw*z,ww=(w*w)+(w*w)-1.f;
    float dx=image_float(aim,0x10),dy=image_float(aim,0x14),sourcez=image_float(aim,0x18);
    float localz=((z*z)+(z*z)+ww)*sourcez+((xnw+zy)*dy+(zx-ynw)*dx);
    float xy=(x+x)*y;
    float localx=((ynw+zx)*sourcez+(xy-znw)*dy)+((x*x)+(x*x)+ww)*dx;
    if(!(azimuth>=3.1415927410125732f) && game_atan2(__builtin_fabsf(localz),localx)>azimuth){admitted=false;return 0;}
    if(!(elevation>=1.5707963705062866f)){
        float localy=(sourcez*(zy-xnw)+(xy+znw)*dx)+((y*y)+(y*y)+ww)*dy;
        float tangent;if(!math.scalar146c70e80 || math.scalar146c70e80(math.context,elevation,tangent))return 2;
        admitted=!(localy*localy>(localz*localz+localx*localx)*(tangent*tangent));return 0;
    }
    admitted=true;return 0;
}
inline unsigned ir_launch_direction_admitted(const unsigned char* aim,const float* q,float azimuth,float elevation,
        bool fused,bool& admitted){
    IrLaunchAngularDispatch dispatch{fused};
    return ir_launch_direction_admitted(aim,q,azimuth,elevation,{&dispatch,ir_launch_tangent_service},admitted);
}
}
