#pragma once
// Aircraft-side engagement core, stage 2 (specs/stage2-core-design.md).
// Slice 1: keys -> control record -> release gate -> paired selector -> queued requests.
// Every game function named here is aces.exe 2.61.0.69. The components it binds
// (cm_controller_select.h, weapon_request.h, countermeasure_inventory.h) are the checked
// ones; this file adds only the order of calls and the state they share.
#include "../cm_controller_select.h"
#include "cm_slider.h"
namespace wt_cm_core {
using namespace wt_sensor;

// ---------------------------------------------------------------- controls
// Steps 1 to 4 of the tick table. One input update, one control record, one tick
// (design section 2). Words are bit histories: bit k is the state k records ago
// (recovery-frame-order.md section 6).
struct CoreControls {
    unsigned pending_trigger14, pending_channel[2];     // FM+423c, +4268, +426c
    unsigned committed_trigger14, committed_channel[2]; // FM+335c, +3388, +338c
    unsigned char cached_trigger14, cached_channel[2];  // FM+a100, +a108, +a109
    // Input application 140deab90 with the controller bytes of this update
    // (1415d6ea0, 1415eb330): trigger 14 is "pressed -> |= 1; released -> clear bit 0
    // only if bit 1 is set"; a channel word is only ORed with 1.
    void input(bool flare_key,bool chaff_key){
        if(flare_key || chaff_key)pending_trigger14|=1u;
        else if(pending_trigger14&2u)pending_trigger14&=~1u;
        if(flare_key)pending_channel[0]|=1u;
        if(chaff_key)pending_channel[1]|=1u;
    }
    // 140df5bbf..140df90ae then 143195410: the record is copied before the shift
    // 14385c660, so its bit 0 is the live state; the tick commits that record.
    void record_and_commit(){
        committed_trigger14=pending_trigger14;
        committed_channel[0]=pending_channel[0];committed_channel[1]=pending_channel[1];
        pending_trigger14<<=1;pending_channel[0]<<=1;pending_channel[1]<<=1;
    }
    // Control interface FM+4f38, vtable 146d971b0 (ir_fm_integration_controls.h).
    unsigned char state_slot28(unsigned c){return c==14?static_cast<unsigned char>(committed_trigger14&1u):0;}
    int count_slot30(unsigned c){return c==14?cached_trigger14:0;}
    void reset_slot38(unsigned c){if(c==14)cached_trigger14=state_slot28(14);}
    unsigned char channel_state_slot78(unsigned ch){return static_cast<unsigned char>(committed_channel[ch&1]&1u);}
    unsigned char channel_seen_slot80(unsigned ch){return cached_channel[ch&1];}
    void channel_reset_slot88(unsigned ch){cached_channel[ch&1]=channel_state_slot78(ch);}
};

// ---------------------------------------------------------------- guns
// Values a freshly loaded countermeasure RocketGun has on the player's own intact
// aircraft, each traced in specs/recovery-gun-state.md.
enum : unsigned {kMaxGroups=2,kMaxGuns=16,kMaxSelection=64};
struct CoreGun {
    unsigned flat_index;            // position in the unit's gun array (seed input)
    int capacity;                   // params+9c
    unsigned char cluster;          // low byte of bulletsCluster, params+a0
    InventoryGroup groups[kMaxGroups];
    CmSelectorGun select;           // its inventory points at groups
    WeaponAdmissionState admit;     // +324.. +8cc
    WeaponRequestQueue queue;       // +630 count, +634 storage
    bool listed;                    // member of the controller's active list
};
struct CoreEvent {unsigned tick;unsigned char kind,gun,value,extra;}; // kind 1 fire, 2 admitted
struct Core {
    CoreControls controls;
    CoreGun guns[kMaxGuns];unsigned gun_count;
    CmSelectorGun* pointers[kMaxGuns];
    CmSelectorEntry entries[kMaxSelection];unsigned char group_indices[kMaxGroups];
    float step;                     // FM+4ea8
    unsigned tick;float now;
    unsigned char mode35;           // [147bbde80]+35; read only for guns that are not "separate"
    int status;                     // 0, or a dependency code that stops the run
    CoreEvent events[32];unsigned event_count;
    void event(unsigned char kind,unsigned char gun,unsigned char value,unsigned char extra=0){
        if(event_count<32)events[event_count++]={tick,kind,gun,value,extra};
    }
};
enum : int {kDependencySelector=1,kDependencyQueue=2};

// groups 1: one set, count[0] of it; `alternating` is the fixed flare/chaff pattern of the
// "with_chaff" launchers. groups 2: flares then chaff, as cm_slider.h gives them. A group
// the loader opened with count 0 stays present.
struct GunLoad {unsigned flat_index;int capacity;unsigned char belt,separate,cluster,alternating;int groups;int count[2];};
// Constructor 1413ddf20 over 141447540, then the loader's stores, then one status
// refresh 14144ad90 on the intact aircraft (recovery-gun-state.md sections 1, 2, 4).
inline void core_load_gun(CoreGun& g,const GunLoad& load){
    g=CoreGun{};g.flat_index=load.flat_index;g.capacity=load.capacity;g.cluster=load.cluster;
    unsigned n=0;
    // Ammunition groups in row order: the launcher's default set (flares) first, the
    // second row's set after it (recovery-cm-loadout-selection.md section 4).
    g.groups[n]=InventoryGroup{load.count[0],1,load.alternating?1:0,{true,0,0.f}};++n;
    if(load.groups>1){g.groups[n]=InventoryGroup{load.count[1],0,1,{true,1,1.f}};++n;}
    auto& s=g.select;s.key=g.flat_index;s.vtable_key=0x146da8458ull;
    s.inventory=InventoryGun{true,true,false,load.belt,0,0x40100u,0x8001u,false,false,0,
        static_cast<short>(load.capacity),n,g.groups};
    s.selected62c=0;s.pending528=0;s.external4c8=1;s.separate4c9=load.separate;s.realistic4ca=0;
    s.salvo4cc=2;s.kind14=14;s.field298=-1.f;s.field29c=-1.f;s.pylon2a4=-1;s.block2e2=0;s.mask2e4=1;
    s.pylon_table_present=false;s.pylon_first_types=nullptr;s.pylon_count=0;
    auto& a=g.admit;
    a.enabled324=1;a.disabled8cc=0;a.flag706=0;a.flag325=0;a.flag328=0;a.flag2e3=0;a.flag329=1;
    a.mask4d8=0xff;a.group62d=0;a.active52a=0;a.pending528=0;a.flag642=0;a.flag2c3=0;a.flag641=0;
    a.flag705=0;a.flag2e0=1;a.flag720=0;a.deadline648=0.f;a.charge724=0.f;a.interval4dc=0.f;a.mode548=0;
    g.queue=WeaponRequestQueue{};g.listed=false;
}
inline bool core_slider_gun(GunLoad& out,unsigned flat_index,int capacity,unsigned char separate,int value,int maximum){
    SliderLoad s;if(!slider_load(value,maximum,capacity,s))return false;
    out=GunLoad{flat_index,capacity,0,separate,1,0,s.groups,{s.count[0],s.count[1]}};return true;
}
inline void core_start(Core& c,const GunLoad* loads,unsigned count,float step){
    c=Core{};c.step=step;c.gun_count=count<kMaxGuns?count:kMaxGuns;
    for(unsigned j=0;j<c.gun_count;++j){core_load_gun(c.guns[j],loads[j]);c.pointers[j]=&c.guns[j].select;}
    for(unsigned j=0;j<c.gun_count;++j)c.guns[j].select.inventory.groups=c.guns[j].groups;
}

// ---------------------------------------------------------------- admission binding
// Admission 1413e18f0 for gun g with the inputs the game reads from the gun, its
// params and its owner (decompile 1413e18f0; recovery-gun-state.md section 4).
struct AdmissionServices {
    Core& core;CoreGun& gun;
    bool damage(){return false;}                // 14144d6d0 on an intact weapon
    bool owner_predicate(){return true;}        // 140fd7c60(owner+50); unreached: params+1b is 0
    float metric1d0(){return 0.f;}              // unreached: owner+94 lacks 0x18020
    void stop(){}                               // 14166db30: notification only
    void remove_all(){gun.listed=false;}
    void remove_one(){gun.listed=false;}
    void add(){gun.listed=true;}
    void charge_effects(){}                     // unreached: shootingCharge is -1
};
inline void core_admit(Core& c,CoreGun& g,int requested,float delay,bool force){
    WeaponAdmissionInputs p{};
    p.requested=requested;p.group_remaining=g.groups[g.select.selected62c].remaining;
    p.synchronized_count=g.select.inventory.synchronized_count;
    p.delay=delay;p.delta=c.step;p.now=c.now;p.shooting_charge=-1.f;
    p.owner_present=true;p.obstruction_present=false;p.list_present=true;p.force=force;p.obstruction=0.f;
    p.owner_flags94=0x8001u;p.belt1a=g.select.inventory.flag_1a;p.belt1b=g.select.inventory.flag_1b;
    p.owner_status58=7;p.owner_flag1542=0;p.owner_aux_present=false;p.owner_aux_flag80=false;
    p.owner_kind8c=0;p.owner_mode4458=0;p.owner_flag5418=0;p.owner_flag3dc8=0;p.world478=0.f;p.owner_cfc=0.f;
    g.admit.group62d=g.select.selected62c; // both name the gun's group byte pair +62c/+62d
    g.admit.pending528=g.select.pending528;
    AdmissionServices services{c,g};
    unsigned char before=g.admit.active52a;
    admit_weapon_request(g.admit,p,services);
    g.select.pending528=g.admit.pending528;
    if(!before && g.admit.active52a)c.event(2,static_cast<unsigned char>(&g-c.guns),g.admit.pending528,g.select.selected62c);
}

// ---------------------------------------------------------------- selector binding
struct SelectorServices {
    Core& core;
    CoreGun& of(CmSelectorGun& s){
        auto offset=reinterpret_cast<const char*>(&s)-reinterpret_cast<const char*>(&core.guns[0].select);
        return core.guns[static_cast<unsigned>(offset)/sizeof(CoreGun)];
    }
    bool damage_14144d6d0(CmSelectorGun&,bool& damaged){damaged=false;return true;}
    bool reserve_selection(CmSelectorBuffer& b,unsigned wanted){
        if(wanted>kMaxSelection)return false;
        b.entries=core.entries;b.storage_capacity=kMaxSelection;return true;
    }
    void release_selection(CmSelectorBuffer&){}
    bool owner_pose_slot88(){return true;}      // owner interface +88: pose read, no state
    void no_launchers_1419bb2a0(int,int,int){}  // HUD message
    bool set_count_slot_e0(CmSelectorGun&,int){return false;}   // network force only
    bool category_counter_141489850(unsigned){return false;}    // kinds 3..9 only
    bool fm_fire_143270c90(){return false;}                     // internal bays only
    bool selection_event_1430cbd30(){return true;}              // event to the HUD
    bool warning_after_attempt(CmSelectorGun*const*,unsigned,int){return true;}
    bool admit_slot120(CmSelectorGun& s,int requested,float delay,float,float,bool force){
        core_admit(core,of(s),requested,delay,force);return true;
    }
    bool queue_1413e13d0(CmSelectorGun& s,const unsigned char* indices,unsigned n,float delay,float,float,bool force){
        CoreGun& g=of(s);g.queue.selected=static_cast<unsigned char>(g.select.selected62c);g.queue.pending=g.select.pending528;
        auto admission=[&](WeaponRequestQueue& q,unsigned count){
            g.select.selected62c=q.selected;g.select.pending528=q.pending;
            core_admit(core,g,static_cast<int>(count),delay,force);q.pending=g.select.pending528;
        };
        if(!queue_weapon_request(g.queue,indices,n,admission))return false;
        g.select.selected62c=g.queue.selected;g.select.pending528=g.queue.pending;g.admit.pending528=g.queue.pending;return true;
    }
};

// ---------------------------------------------------------------- one tick, slice 1
// Steps 1 to 4 and 7 of the tick table. key_bits: bit 0 flare key, bit 1 chaff key.
inline int core_tick_command(Core& c,unsigned tick,unsigned key_bits,float now){
    if(c.status)return c.status;
    c.tick=tick;c.now=now;c.event_count=0;
    c.controls.input(key_bits&1u,key_bits&2u);
    c.controls.record_and_commit();
    // 141489de0, trigger loop entry 14 (14148be8a..14148bfab). owner+f69 bit 0x20 is
    // clear in ordinary flight (recovery-frame-order.md section 5).
    CmControlRequest request=cm_countermeasure_control_request(0,c.controls);
    if(!request.active)return 0;
    // Release limits 14147f7b0 pass for the rocket-gun getters (same section, item 5).
    unsigned first,second;cm_countermeasure_effective_masks(request.mask,c.controls,first,second);
    c.event(1,0xff,static_cast<unsigned char>(request.mask),static_cast<unsigned char>(first|second));
    CmSelectorInputs in{};in.first_mask=first;in.second_mask=second;
    in.salvo3628=0;                     // FM+3628 from [147b6f0db]: set only by a salvo action
    in.selected_mismatch_override=false;in.delta=c.step;in.now=now;
    CmSelectorWorld world{};world.network_force=false;world.mode35=c.mode35;world.flag372=0;world.flag373=0;
    world.flag48c=0;world.fm_flag7da8=0;world.fm_field2b64=0.f;world.player_event100=true;
    CmSelectorBuffer buffer{c.entries,0,0,kMaxSelection,c.group_indices,kMaxGroups};
    SelectorServices services{c};
    if(!cm_select_countermeasures(c.pointers,c.gun_count,in,world,buffer,services))c.status=kDependencySelector;
    return c.status;
}
}
