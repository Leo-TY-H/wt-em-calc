#pragma once
#include "finite_response.h"
#include "optical_band.h"
namespace wt_sensor {
struct CandidatePose {float position[3],velocity[3],quaternion[4];};
struct CandidateSignatureRequest {
    u32 family,mask;float source_scale;
    float incoming[12],projected[4],frame_direction[3],cosine,distance,start,end;
};
struct CandidateServices {
    void* context;
    CandidatePose (*pose)(void*,float);
    void (*bounds)(void*,int,float*);
    void (*extent_bounds)(void*,float*);
    void (*signature)(void*,CandidateSignatureRequest&,Record&);
};
// 14414ba40. All target data is queried in native order through these services.
// Callback producers must provide native state or report a dependency to their caller.
inline bool optical_candidate(u32 family,float cosine,const float* frame,float start,float end,
                              u32 mask,float gain,float threshold,bool sides,bool fused,
                              BandCandidate& out,const CandidateServices& service){
    CandidatePose pose=service.pose(service.context,end);float bounds[6];service.bounds(service.context,-1,bounds);
    float p[48]{};for(unsigned i=0;i<12;++i)p[i]=frame[i];
    p[12]=p[18]=cosine;p[13]=p[19]=1000000.f;p[15]=p[21]=1.f;p[16]=p[22]=1.f;
    p[24]=p[26]=1.f;for(unsigned i=0;i<3;++i){p[27+i]=pose.position[i];p[35+i]=(bounds[i+3]+bounds[i])*.5f;}
    for(unsigned i=0;i<4;++i)p[30+i]=pose.quaternion[i];p[34]=pose.position[1];
    service.extent_bounds(service.context,bounds);for(unsigned i=0;i<3;++i)p[38+i]=bounds[i+3]-bounds[i];p[41]=1.f;
    unsigned char packet[192];__builtin_memcpy(packet,p,192);packet[0x64]=sides;
    alignas(4) unsigned char geometry[64]{};if(!finite_response(packet,geometry,fused))return false;
    float g[13];__builtin_memcpy(g,geometry,52);
    float x=pose.quaternion[0],y=pose.quaternion[1],z=pose.quaternion[2],w=pose.quaternion[3];
    float nw=-2.f*w,a=y*nw,b=x*nw,c=nw*z,zx=x*(z+z),yz=(z+z)*y,xy=(x+x)*y;
    float ww=(w*w+w*w)+-1.f,xx=(x*x+x*x)+ww,yy=(y*y+y*y)+ww,zz=(z*z+z*z)+ww;
    float u=g[0],v=g[1],t=g[2],nv=-v;
    CandidateSignatureRequest request{};request.family=family;request.mask=mask;
    request.incoming[0]=nv*(xy-c)-(u*xx+t*(a+zx));
    request.incoming[1]=nv*yy-(u*(xy+c)+(yz-b)*t);
    request.incoming[2]=nv*(b+yz)-(u*(zx-a)+t*zz);
    request.frame_direction[0]=((a+zx)*frame[2]+(xy-c)*frame[1])+xx*frame[0];
    request.frame_direction[1]=((yz-b)*frame[2]+(xy+c)*frame[0])+yy*frame[1];
    request.frame_direction[2]=zz*frame[2]+((b+yz)*frame[1]+(zx-a)*frame[0]);
    for(unsigned i=0;i<4;++i)request.projected[i]=g[8+i];
    request.cosine=cosine;request.distance=g[3];request.start=start;request.end=end;
    Record record{};service.signature(service.context,request,record);float signature[15];__builtin_memcpy(signature,record.bytes,60);
    float strength=gain*signature[0];strength=strength*request.projected[3];if(strength<threshold)return false;
    float ix=request.incoming[0],iy=request.incoming[1],iz=request.incoming[2],rx=signature[1],ry=signature[2],rz=signature[3];
    if(-rx==ix && -ry==iy && -rz==iz)copy3(out.direction,g);
    else{
        float wy=(w+w)*y,wx=w*(x+x),zw=(z+z)*w;
        out.direction[0]=((wy+zx)*rz+(xy-zw)*ry)+xx*rx;
        out.direction[1]=((yz-wx)*rz+(zw+xy)*rx)+yy*ry;
        out.direction[2]=zz*rz+((wx+yz)*ry+(zx-wy)*rx);
    }
    out.distance=g[3];out.strength=strength;
    float ca=iy*rx-ix*ry,cb=ix*rz-rx*iz,cc=iz*ry-iy*rz;
    out.cross=(ca*ca+cb*cb)+cc*cc;copy3(out.auxiliary,signature+8);return true;
}
}
