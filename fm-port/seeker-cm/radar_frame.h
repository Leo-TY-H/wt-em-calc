#pragma once
#include "finite_response.h"
namespace wt_sensor {
// Raw current loaded mode properties (0x150 bytes), query (0xd8 bytes), and
// 24-float result. The query pointer slot +0x80 is represented by `properties`.
// 14413b820..14413cd6c. Scene/illumination/ground inputs are explicit.
inline bool radar_finite_frame(const unsigned char* properties,const unsigned char* query,
                               float* out,bool doppler_width,bool fused){
    float p[84],s[54];__builtin_memcpy(p,properties,336);__builtin_memcpy(s,query,216);
    float target[3]={s[34],s[35],s[36]},effective[3]={s[34],s[35],s[36]};u32 family;__builtin_memcpy(&family,properties+0x124,4);
    if(query[0xcd]==1 && (family==1 || family==2)){
        float delta=smax(0.f,target[1]-s[50]),a=p[79],va=p[80],b=p[81],vb=p[82];
        if(delta<=b){
            if(b<a){float t=a;a=b;b=t;t=va;va=vb;vb=t;}
            float coefficient=va;
            if(delta>=b)coefficient=vb;
            else if(delta>a){float denominator=b-a,increment=0.f;if(magnitude(denominator)>4.e-19f)increment=((delta-a)*(vb-va))/denominator;coefficient=increment+va;}
            effective[1]=target[1]-delta*(coefficient+coefficient);
        }
    }
    auto sensor=[&](unsigned frame,unsigned lobes,float strength,float* result){
        float values[48]{};for(unsigned i=0;i<12;++i)values[i]=s[frame+i];for(unsigned i=0;i<13;++i)values[12+i]=p[lobes+i];
        values[26]=fvalue(0x3faa9fbe);for(unsigned i=0;i<3;++i){values[27+i]=effective[i];values[35+i]=s[41+i];values[38+i]=s[44+i];}
        for(unsigned i=0;i<4;++i)values[30+i]=s[37+i];values[34]=target[1];values[41]=strength;values[42]=s[53];
        for(unsigned i=0;i<4;++i)values[44+i]=p[69+i];
        unsigned char packet[192],output[64]{};__builtin_memcpy(packet,values,192);packet[0x64]=query[0xcc];packet[0xac]=properties[0x110];
        if(!finite_response(packet,output,fused))return false;__builtin_memcpy(result,output,52);return true;
    };
    auto centroid=[&](){
        float x=s[37],y=s[38],z=s[39],w=s[40],cx=s[41],cy=s[42],cz=s[43];
        float zx=(z+z)*x,wy=(w+w)*y,yz=y*(z+z),wx=w*(x+x),zw=(z+z)*w,xy=(x+x)*y;
        float ww=(w*w+w*w)+(-1.f),xx=(x*x+x*x)+ww,yy=(y*y+y*y)+ww,zz=(z*z+z*z)+ww;
        out[21]=(((wy+zx)*cz+(xy-zw)*cy)+xx*cx)+target[0];
        out[22]=(((yz-wx)*cz+(zw+xy)*cx)+yy*cy)+target[1];
        out[23]=(((wx+yz)*cy+(zx-wy)*cx)+target[2])+zz*cz;
    };
    float baseline[3]={s[25]-s[9],s[26]-s[10],s[27]-s[11]};
    float norm2=(baseline[2]*baseline[2]+baseline[1]*baseline[1])+baseline[0]*baseline[0];
    bool active=properties[0x3c]==1,bistatic=active && (norm2>1.f || properties[0x130]==1);float t[13],v[13];
    if(active){
        float strength=((p[14]*s[52])*p[13])*p[33];if(!sensor(0,0,strength,t))return false;
        if(bistatic){centroid();if(!sensor(16,20,strength*t[11],v))return false;}
        else{if((t[11]*t[11])*strength<s[53])return false;__builtin_memcpy(v,t,52);}
    }else{if(!sensor(16,20,p[33]*s[52],v))return false;__builtin_memcpy(t,v,52);}
    centroid();out[0]=active?(bistatic?((p[13]*p[14])*t[11]):((p[14]*t[11])*p[13])):0.f;
    out[1]=v[11]*p[33];out[2]=active?v[12]*t[12]:v[12];
    for(unsigned i=0;i<3;++i){out[3+i]=v[i];out[6+i]=t[i];}
    float distance=__builtin_sqrtf(norm2);out[9]=v[3];out[10]=t[3];out[11]=bistatic?((v[3]-distance)+t[3])*.5f:v[3];out[12]=v[4];
    for(unsigned i=0;i<3;++i){out[13+i]=bistatic?(v[5+i]+t[5+i])*.5f:v[5+i];out[16+i]=bistatic?(t[8+i]+v[8+i])*.5f:v[8+i];}
    float rv[3],tv[3];for(unsigned i=0;i<3;++i){rv[i]=s[28+i]-s[47+i];tv[i]=s[12+i]-s[47+i];}
    auto dot=[](const float* a,const float* b,unsigned order){float x=a[0]*b[0],y=a[1]*b[1],z=a[2]*b[2];return order==0?(z+y)+x:order==1?(y+z)+x:z+(y+x);};
    float base=0.f;
    if(bistatic){float difference[3];for(unsigned i=0;i<3;++i)difference[i]=s[12+i]-s[28+i];base=dot(baseline,difference,0)*(distance>4.e-19f?-1.f/distance:-0.f);}
    if(doppler_width){
        float maximum=smax(smax(v[8],v[9]),v[10]),scale=(v[4]*.5f)*maximum;unsigned axis=bistatic || !active?16:0;float delta[3];for(unsigned i=0;i<3;++i)delta[i]=s[axis+i]*scale;
        auto endpoint=[&](const float* direction,const float* velocity,bool plus,unsigned order,bool negative){
            float point[3];for(unsigned i=0;i<3;++i)point[i]=plus?direction[i]+delta[i]:direction[i]-delta[i];
            float length=__builtin_sqrtf((point[2]*point[2]+point[1]*point[1])+point[0]*point[0]);float inverse=length>4.e-19f?(negative?-1.f:1.f)/length:(negative?-0.f:0.f);
            return dot(point,velocity,order)*inverse;
        };
        if(bistatic){float positive=((endpoint(t,tv,true,1,false)+base)+endpoint(v,rv,true,0,false))*.5f;
            float negative=((endpoint(t,tv,false,1,false)+base)+endpoint(v,rv,false,0,false))*.5f;out[19]=(negative+positive)*.5f;out[20]=positive-negative;
        }else{float positive=endpoint(v,rv,true,0,false),negative=endpoint(v,rv,false,1,true),value=negative+positive;out[19]=.5f*value;out[20]=value;}
    }else if(bistatic){float value=rv[0]*v[0]+dot(t,tv,2);value=value+base;out[19]=(value+(rv[2]*v[2]+rv[1]*v[1]))*.5f;out[20]=0.f;}
    else{out[19]=dot(v,rv,2);out[20]=0.f;}
    return true;
}
}
