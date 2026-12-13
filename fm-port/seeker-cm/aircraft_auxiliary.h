#pragma once
#include "aircraft_source.h"
namespace wt_sensor {
struct AircraftAuxiliarySource {
    void* context;bool (*signature)(void*,CandidateSignatureRequest&,Record&);
    bool (*maximum)(void*,unsigned,unsigned,float,float&);
};
struct AircraftAuxiliaryList {const AircraftAuxiliarySource* sources;unsigned count;bool bound;};
//1430fd120 (family bits94) and1430f8260 (family bits12). Output vector fields
//are weighted sums, intentionally not normalized here. Source order is native.
inline bool aircraft_auxiliary_signature(const AircraftAuxiliaryList& list,unsigned families,
        CandidateSignatureRequest& request,Record& output){
    Record out{};
    if(families>>(request.family&31)&1){
        if(!list.bound || (list.count && !list.sources))return false;
        float sum=0.f,fields[12]{};unsigned mask=0,metadata=0;
        for(unsigned j=0;j<list.count;++j){const auto& source=list.sources[j];Record r;
            if(!source.signature || !source.signature(source.context,request,r))return false;
            float signal=aircraft_source_field(r,0);
            if(sum<signal)metadata=aircraft_source_word(r,56);
            sum=sum+signal;
            for(unsigned k=0;k<12;++k)fields[k]=fields[k]+aircraft_source_field(r,4+4*k)*signal;
            mask|=aircraft_source_word(r,52);
        }
        aircraft_source_store(out,0,sum);
        for(unsigned k=0;k<12;++k)aircraft_source_store(out,4+4*k,fields[k]);
        aircraft_source_store_word(out,52,mask);aircraft_source_store_word(out,56,metadata);
    }
    output=out;return true;
}
struct AircraftFireBone {unsigned short node,padding;unsigned part;};
struct AircraftSpecialSignature {
    bool bound;unsigned char enabled5360;float maximum2460,signal2464,position2468[3],extents2474[3];
    const AircraftFireBone* bones2498;unsigned bone_count24a8;
    const unsigned long long* active_parts1860;
    const float (*matrices)[16];unsigned matrix_count;float model_offset[3];
};
//140e5dd60. This producer returns its own unweighted coordinates. The parent
//adds them as returned; it does not retroactively weight them by this signal.
inline bool aircraft_special_signature(const AircraftSpecialSignature& s,
        const AircraftUnitSignatureGlobals& g,const CandidateSignatureRequest& q,Record& output){
    if(!s.bound)return false;Record out{};
    for(unsigned j=0;j<3;++j)aircraft_source_store(out,4+j*4,-q.incoming[j]);
    if(q.family==4 && s.enabled5360){
        float multiplier=0.f;
        if(q.mask&g.engine_ir_mask)multiplier=g.engine_fire_brightness0cc;
        if(q.mask&g.body_ir_mask)multiplier=multiplier+g.fire_brightness074;
        if(!(double(multiplier)<.001)){ //1472bbd48, double comparison
            float position[3];unsigned accepted=0;
            if(!s.bone_count24a8){__builtin_memcpy(position,s.position2468,12);accepted=1;}
            else{
                if(!s.bones2498)return false;for(unsigned j=0;j<3;++j)position[j]=0.f;
                for(unsigned j=0;j<s.bone_count24a8;++j){const auto& bone=s.bones2498[j];bool active=bone.part==0xffffffffu;
                    if(!active && bone.part<192){if(!s.active_parts1860)return false;active=(s.active_parts1860[bone.part/64]>>(bone.part&63)&1)!=0;}
                    if(!active)continue;
                    if(!s.matrices || bone.node>=s.matrix_count)return false;const float* m=s.matrices[bone.node];
                    for(unsigned k=0;k<3;++k){
                        float side=m[8+k]*s.position2468[2]+m[4+k]*s.position2468[1];
                        float translation=m[12+k]+s.model_offset[k];
                        position[k]=((m[k]*s.position2468[0]+position[k])+side)+translation;
                    }
                    ++accepted;
                }
                if(accepted){float inverse=1.f/float(accepted);for(unsigned j=0;j<3;++j)position[j]=position[j]*inverse;}
            }
            if(accepted){
                aircraft_source_store(out,0,multiplier*s.signal2464);
                for(unsigned j=0;j<3;++j){aircraft_source_store(out,16+4*j,position[j]);aircraft_source_store(out,32+4*j,s.extents2474[j]);}
            }
        }
    }
    output=out;return true;
}
}
