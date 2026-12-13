#pragma once
namespace wt_sensor {
// 1413e18f0..1413e1f41. Offset suffixes deliberately preserve unresolved field
// meanings. The caller owns these fields; this function never creates a shot.
struct WeaponAdmissionState {
    unsigned char enabled324,disabled8cc,flag706,flag325,flag328,flag2e3;
    unsigned char flag329,mask4d8,group62d,active52a,pending528,flag642;
    unsigned char flag2c3,flag641,flag705,flag2e0,flag720;
    float deadline648,charge724,interval4dc;
    int mode548;
};
struct WeaponAdmissionInputs {
    int requested,group_remaining,synchronized_count;
    float delay,delta,now,shooting_charge;
    bool owner_present,obstruction_present,list_present,force;
    float obstruction;
    unsigned owner_flags94;
    unsigned char belt1a,belt1b,owner_status58,owner_flag1542;
    bool owner_aux_present,owner_aux_flag80;
    unsigned short owner_kind8c;
    unsigned char owner_mode4458,owner_flag5418,owner_flag3dc8;
    float world478,owner_cfc;
};
inline int request_signed_byte(unsigned char b){return b<128?int(b):int(b)-256;}
// Services: damage(), owner_predicate(), metric1d0(), stop(), remove_all(),
// remove_one(), add(), charge_effects(). The last service contains the original
// attachment/visual calls only; charge accumulation and admission stay here.
// Services must preserve original order and may not replace admission policy.
template<class Services> inline void admit_weapon_request(WeaponAdmissionState& s,
        const WeaponAdmissionInputs& p,Services& service){
    if(s.enabled324!=1 || s.disabled8cc)return;
    auto finish=[&](){if(s.pending528)s.flag2e0=0;};
    auto stop=[&](){
        if(!(p.now>=s.deadline648) && ((s.flag325|s.flag328)&1) && !s.flag2e3)s.deadline648=0.f;
        s.flag706=1;s.active52a=0;service.stop();
        if(p.list_present)service.remove_all();
    };
    if(s.flag706 || s.flag328 || s.flag325 || !s.flag329){stop();return;}
    if(s.mode548!=1 && s.mode548!=3 && p.owner_present &&
       (p.owner_flags94&0x18020)==0x18020 && p.owner_mode4458==1){
        float metric=service.metric1d0();unsigned bits;__builtin_memcpy(&bits,&metric,4);
        bits&=0x7fffffffu;__builtin_memcpy(&metric,&bits,4);
        if(!(metric>=0x1p-23f)){
            if(p.owner_flag5418!=1 || p.owner_flag3dc8){stop();return;}
        }else{
            float difference=p.world478-p.owner_cfc;
            if(difference>service.metric1d0()){stop();return;}
        }
    }
    if(!(unsigned(s.mask4d8)&(1u<<(s.group62d&31)))){stop();return;}
    if(p.requested==0 || s.active52a){
        if(p.requested!=0 && s.active52a==1){
            unsigned char n=static_cast<unsigned char>(s.pending528+unsigned(p.requested));
            s.pending528=request_signed_byte(n)<0?255:n;
        }else if((s.active52a && p.requested==0) ||
                 (!s.active52a && p.requested==0 && s.flag642)){
            if(request_signed_byte(s.pending528)<=0){
                service.stop();s.active52a=0;s.flag642=0;
                if(p.list_present)service.remove_one();
            }
        }
        finish();return;
    }
    if(p.obstruction_present && !(0.f>p.obstruction)){finish();return;}
    bool blocked=true;
    if(!service.damage()){
        int count=p.group_remaining;
        if(p.belt1a==1 && (p.belt1b!=1 || !service.owner_predicate()))count=p.synchronized_count;
        if(count!=0){
            if(s.flag2c3!=1)blocked=false;
            else if(p.belt1b==1 && !(s.deadline648>p.now)){
                if(service.owner_predicate())blocked=false;
                else if(p.owner_flag1542==1 && p.owner_aux_present)blocked=p.owner_aux_flag80;
            }
        }
        if(!blocked && p.shooting_charge>0.f){
            s.flag720=1;s.charge724=p.shooting_charge*p.delta+s.charge724;
            service.charge_effects();
            if(1.f>s.charge724)return;
            s.charge724=1.f;
        }
    }
    if(service.damage())return;
    if(blocked && p.owner_status58!=1)return;
    if(s.flag641)return;
    if(p.owner_status58==1 && !p.force && s.interval4dc>1.f && p.owner_kind8c==3 &&
       !service.owner_predicate())return;
    s.pending528=static_cast<unsigned char>(p.requested);
    float deadline=p.now+p.delay;
    // MAXSS selects the second operand for unordered/equal comparisons.
    s.deadline648=deadline>s.deadline648?deadline:s.deadline648;
    s.active52a=1;s.flag705=0;s.flag2c3=0;
    if(p.list_present)service.add();
    finish();
}
struct WeaponRequestQueue {
    unsigned count;
    unsigned char selected,pending,storage[6];
};
// Current 1413e13d0..1413e18e3, inline request domain (count/request <= 6).
// Larger empty-queue requests use a native allocation branch, not a six-shot
// gameplay limit. Return false before mutation for that unsupported boundary.
// Admission receives the temporarily selected group and may change pending.
template<class Admission> inline bool queue_weapon_request(WeaponRequestQueue& q,
        const unsigned char* requested,unsigned n,Admission& admission){
    if(q.count>6 || n>6)return false;
    if(q.count){
        unsigned take=n<6-q.count?n:6-q.count;
        q.pending=static_cast<unsigned char>(q.pending+take);
        for(unsigned j=0;j<take;++j)q.storage[q.count+j]=requested[j];
        q.count+=take;
    }else{
        unsigned char previous=q.selected;
        if(n)q.selected=requested[0];
        admission(q,n);
        unsigned pending=static_cast<unsigned>(request_signed_byte(q.pending));
        unsigned take=n<pending?n:pending;
        for(unsigned j=0;j<take;++j)q.storage[j]=requested[j];
        q.count=take;if(!take)q.selected=previous;
    }
    return true;
}
}
