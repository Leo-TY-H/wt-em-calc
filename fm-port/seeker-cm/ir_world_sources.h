#pragma once
#include "ir_scene.h"
namespace wt_sensor {
// Logical views of the fields used by 1405fb4f0/1405fe400/1405fe590/1405fe790.
// Keys identify native object identity; they are not source IDs or sort keys.
struct IrWorldUnit {
    unsigned long long key,source_key;unsigned identity,flags90,flags94,activity88;
    unsigned short kind8c,statusf90;unsigned char side1010,auxd8;
    bool auxiliary_present,predicate_present;float radius_squared21c;
};
struct IrWorldProjectile {
    unsigned long long key,source_key;unsigned identity,kind4c;
    unsigned char flag149,flag14a;float clock710,length180,caliber150,cloud374,arming378;
};
struct IrWorldProjectileProperties {bool present;float lifetime110,delay114;};
struct IrWorldSource {
    unsigned long long source_key;const IrWorldUnit* unit;const IrWorldProjectile* projectile;
    const IrSceneSource* optical;
};
struct IrWorldSourceServices {
    void* context;unsigned global_flags;float visibility_setting;
    // A successful missing lookup writes nullptr. Unknown/unavailable => 2.
    unsigned (*unit)(void*,unsigned,const IrWorldUnit*&);
    // kind: 0=1405eb1d0, 1=1405dd6d0, 2=140600d40, 3=1405ee0c0.
    unsigned (*projectile)(void*,unsigned,unsigned,const IrWorldProjectile*&);
    unsigned (*source)(void*,unsigned long long,IrWorldSource&);
    unsigned (*category)(void*,const IrWorldUnit&,unsigned char&); // 140576ce0
    unsigned (*predicate)(void*,const IrWorldUnit&,const IrWorldUnit&,bool&);
    unsigned (*related)(void*,const IrWorldUnit&,const IrWorldUnit&,bool&); // 1405fe8e0
    // paired=true: calls140d19f70 twice and returns OR(flags)&2 ==0.
    // paired=false: calls140d14e70, preserving its byte-to-bool result.
    unsigned (*visible)(void*,const IrWorldUnit&,const IrWorldUnit&,bool,bool&);
    // Resolves/refreshes body+58 with native14023b4a0 generation semantics.
    unsigned (*owner)(void*,const IrWorldProjectile&,const IrWorldUnit*&);
    unsigned (*properties)(void*,const IrWorldProjectile&,IrWorldProjectileProperties&);
    unsigned (*special)(void*,const IrWorldProjectile&,bool&); // virtual+1c0
    unsigned (*distance)(void*,const IrWorldProjectile&,float&); // virtual+120
};
inline unsigned ir_world_unit_category(const IrWorldUnit& u,const IrWorldSourceServices& s,unsigned& category){
    category=1;if((~u.flags94&0x8001u)==0)return 0;
    category=2;if(u.kind8c!=5)return 0;
    category=3;if((~u.flags94&0x18020u)!=0)return 0;
    if(!s.category)return 2;unsigned char kind=0;if(s.category(s.context,u,kind))return 2;category=unsigned(kind)+3;return 0;
}
inline bool ir_world_basic_unit(const IrWorldUnit& u){return (u.activity88 || u.kind8c==13) && !(u.flags90&0x1000014u);}
inline bool ir_world_team_allowed(const IrWorldUnit& u,const IrWorldUnit& observer,const IrSceneQuery& q,const IrWorldSourceServices& s){
    return q.option6 || (s.global_flags&0x1080000u) || u.side1010!=observer.side1010;
}
inline unsigned ir_world_unit_eligible(const IrWorldUnit& u,const IrWorldUnit* observer,
        const IrSceneQuery& q,bool paired_visibility,const IrWorldSourceServices& s,bool& accepted){
    accepted=false;unsigned category;if(ir_world_unit_category(u,s,category))return 2;
    if(!(q.selection_flags>>(category&31)&1) || !ir_world_basic_unit(u) ||
       (u.statusf90>=2 && !q.option4) || ((u.flags90&0x80000000u) && u.auxiliary_present && u.auxd8))return 0;
    if(observer){
        if(u.predicate_present){bool reject;if(!s.predicate || s.predicate(s.context,u,*observer,reject))return 2;if(reject)return 0;}
        if(q.option12==1 && q.family-3u<2 && s.visibility_setting>0.f){
            bool visible;if(!s.visible || s.visible(s.context,u,*observer,paired_visibility,visible))return 2;if(!visible)return 0;
        }
        if(!ir_world_team_allowed(u,*observer,q,s))return 0;
    }
    accepted=q.target_radius_min<=u.radius_squared21c;return 0;
}
// 1405fe590: virtual getters are deliberately called in original order,
// including the repeated property and special-state requests.
inline unsigned ir_world_projectile_lifetime(const IrWorldProjectile& p,const IrWorldSourceServices& s,bool& accepted){
    accepted=false;if(!s.properties)return 2;IrWorldProjectileProperties properties;
    if(s.properties(s.context,p,properties) || !properties.present)return 2;
    // Native JA accepts unordered here; its subsequent branch is not equivalent
    // to a guessed positive-age test.
    if(p.clock710>properties.lifetime110)return 0;
    if(s.properties(s.context,p,properties))return 2;
    bool special=false;if(properties.present){if(!s.special || s.special(s.context,p,special))return 2;}
    if(special){if(!(p.clock710>properties.delay114))return 0;}
    else{float distance;if(!s.distance || s.distance(s.context,p,distance))return 2;if(!(distance>=p.arming378))return 0;}
    accepted=true;return 0;
}
inline unsigned ir_world_projectile_eligible(const IrWorldProjectile& p,const IrWorldUnit* observer,
        const IrSceneQuery& q,const IrWorldSourceServices& s,bool& accepted){
    accepted=false;const IrWorldUnit* owner=nullptr;
    if(!s.owner || s.owner(s.context,p,owner))return 2;
    bool alive;if(ir_world_projectile_lifetime(p,s,alive))return 2;if(!alive)return 0;
    if(owner && owner->statusf90<2 && ir_world_basic_unit(*owner) && observer){
        if(owner->predicate_present){bool reject;if(!s.predicate || s.predicate(s.context,*owner,*observer,reject))return 2;if(reject)return 0;}
        if(!q.option5){
            if(owner->key==observer->key)return 0;
            bool related;if(!s.related || s.related(s.context,*observer,*owner,related))return 2;if(related)return 0;
        }
        if(q.option12==1 && owner->key!=observer->key && q.family-5u>=0xfffffffeu && s.visibility_setting>0.f){
            bool visible;if(!s.visible || s.visible(s.context,*owner,*observer,false,visible))return 2;if(!visible)return 0;
        }
        if(!ir_world_team_allowed(*owner,*observer,q,s))return 0;
    }
    float radius=smax(smax(p.length180,p.caliber150)*.5f,p.cloud374);
    if(!(radius*radius>=q.target_radius_min))return 0;
    if(!(q.selection_flags&0x80)){bool special;if(!s.special || s.special(s.context,p,special))return 2;if(special)return 0;}
    accepted=true;return 0;
}
// 1405fe790. No team/category/size restrictions are present in ID lookup.
inline unsigned ir_world_lookup(unsigned identity,const IrWorldSourceServices& s,IrWorldSource& out,bool& found){
    found=false;if(identity==0xffffffffu)return 0;
    if(identity>=0xffff0000u){
        const IrWorldUnit* unit=nullptr;if(!s.unit || s.unit(s.context,identity&0xffffu,unit))return 2;
        if(!unit || !ir_world_basic_unit(*unit))return 0;
        if(!s.source || s.source(s.context,unit->source_key,out))return 2;
    }else{
        const IrWorldProjectile* projectile=nullptr;
        if(!s.projectile || s.projectile(s.context,3,identity,projectile))return 2;if(!projectile)return 0;
        bool alive;if(ir_world_projectile_lifetime(*projectile,s,alive))return 2;if(!alive)return 0;
        if(!s.source || s.source(s.context,projectile->source_key,out))return 2;
    }
    found=true;return 0;
}
// 1405fe400. The interface ID, not its address, selects a current registry object.
inline unsigned ir_world_cached_eligible(unsigned identity,const IrSceneQuery& q,const IrWorldSourceServices& s,bool& accepted){
    accepted=false;const IrWorldUnit* observer=nullptr;
    if(!s.unit || s.unit(s.context,q.context_identity,observer))return 2;
    if(identity>=0xffff0000u){
        const IrWorldUnit* unit=nullptr;if(s.unit(s.context,identity&0xffffu,unit))return 2;if(!unit)return 0;
        return ir_world_unit_eligible(*unit,observer,q,false,s,accepted);
    }
    const IrWorldProjectile* projectile=nullptr;
    for(unsigned kind=0;kind<3;++kind){if(!(q.selection_flags&(0x20u<<kind)))continue;
        if(!s.projectile || s.projectile(s.context,kind,identity,projectile))return 2;if(projectile)break;
    }
    return projectile?ir_world_projectile_eligible(*projectile,observer,q,s,accepted):0;
}
}
