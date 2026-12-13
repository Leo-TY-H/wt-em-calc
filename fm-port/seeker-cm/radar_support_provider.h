#pragma once
namespace wt_sensor {
struct RadarProviderModifiers {const unsigned long long* keys;unsigned count;};
// 14067de90..14067e2e1. The direct-owner arm executes matching modifiers into a
// local vector and then returns the ORIGINAL input. Linked-unit arms retain the
// modified vector. Preserve these side effects and the seemingly odd discard.
// Actual world/ECS generation resolution14067b740/14023b4a0 and each virtual+118
// remain explicit services; missing producers are not treated as identity.
template<class Services> inline bool radar_provider_correction(unsigned handle,unsigned char source_type,float time,
        const float* initial,float* output,Services& services){
    unsigned long long owner=0;bool found=false;if(!services.owner(handle,owner,found))return false;
    float value[3]={initial[0],initial[1],initial[2]};if(!found){for(unsigned j=0;j<3;++j)output[j]=value[j];return true;}
    unsigned long long linked=0;bool linked_present=false;if(!services.linked(owner,linked,linked_present))return false;
    unsigned long long selected=owner;bool retain=false;
    if(linked_present){
        bool present=false;unsigned char status=0;if(!services.resolved(linked,0x848,selected,status,present))return false;retain=present;
        if(!present){const unsigned offsets[4]={0x2e0,0x2f0,0x300,0x310};for(unsigned j=0;j<4;++j){
                if(!services.resolved(linked,offsets[j],selected,status,present))return false;
                if(present && (j==0?status==1:status!=0)){retain=true;break;}
            }
        }
        if(!retain){for(unsigned j=0;j<3;++j)output[j]=initial[j];return true;}
    }
    RadarProviderModifiers modifiers;if(!services.modifiers(selected,modifiers) || (modifiers.count && !modifiers.keys))return false;
    for(unsigned j=0;j<modifiers.count;++j){unsigned char kind;if(!services.type(modifiers.keys[j],kind))return false;
        if(kind==source_type){float next[3];if(!services.direction(modifiers.keys[j],time,value,next))return false;for(unsigned k=0;k<3;++k)value[k]=next[k];}
    }
    for(unsigned j=0;j<3;++j)output[j]=retain?value[j]:initial[j];return true;
}
}
