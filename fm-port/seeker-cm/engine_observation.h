#pragma once
namespace wt_sensor {
// Complete numerical/state selection of 140e5c900..140e5cddc. Current guest
// field mapping is handled by the adapter, not by adding offsets to host objects.
struct EngineObservation {float omega[16];unsigned char afterburner[16];};
static_assert(sizeof(EngineObservation)==80,"Native observation record");
struct EngineObservedUnit {
    unsigned long long identity;
    const unsigned char (*cache)[16];unsigned cache_count;
    bool cache_present;
};
struct EngineObservationWorld {
    bool network_present;unsigned char unit_flag58,network_mode60,override_enabled;
    bool lock_present;unsigned char lock_flags;
    const EngineObservedUnit* const* units;unsigned unit_count,viewer_index;
    unsigned long long source_identity;
};
inline unsigned char observed_engine_byte(float omega){
    // 1472b72ec, 1472a9240, 1472d9d30. MINSS selects second on unordered.
    float speed=omega*9.549296379089355f;
    speed=speed<10000.f?speed:10000.f;
    float scaled=speed*.025499999523162842f;
    unsigned integer=(scaled>=-2147483648.f && scaled<2147483648.f)?
        static_cast<unsigned>(static_cast<int>(scaled)):0x80000000u;
    return static_cast<unsigned char>(integer);
}
// Services only provide the original registry lock/unlock side effects. The
// lookup, cache acceptance and all quantization remain explicit in this port.
template<class Services> inline bool observe_engines(const EngineObservation& current,
        const short* synchronized_omega,const unsigned char* synchronized_afterburner,
        unsigned count,const EngineObservationWorld& world,EngineObservation& output,Services& services){
    if(count>16)return false;
    if(!world.network_present){
        for(unsigned j=0;j<count;++j){output.omega[j]=current.omega[j];output.afterburner[j]=current.afterburner[j];}
    }else if(!(world.unit_flag58&6)){
        // Scalar and all four packed lanes have identical bits at 1472da010
        // and 1472d9e70. Signed int16 conversion precedes float multiplication.
        for(unsigned j=0;j<count;++j){output.omega[j]=float(synchronized_omega[j])*.10471975803375244f;output.afterburner[j]=synchronized_afterburner[j];}
    }else{
        unsigned char bytes[16];for(unsigned j=0;j<count;++j)bytes[j]=observed_engine_byte(current.omega[j]);
        if(world.network_mode60==1 && world.override_enabled){
            bool locked=world.lock_present && !(world.lock_flags&1);
            if(locked)services.lock();
            const EngineObservedUnit* viewer=world.viewer_index<world.unit_count?world.units[world.viewer_index]:nullptr;
            if(locked)services.unlock();
            if(viewer && viewer->cache_present && world.unit_count){
                for(unsigned j=0;j<world.unit_count;++j){
                    if(world.units[j] && world.units[j]->identity==world.source_identity){
                        if(j<0x80000000u && j<viewer->cache_count)__builtin_memcpy(bytes,viewer->cache[j],16);
                        break;
                    }
                }
            }
        }
        for(unsigned j=0;j<count;++j){
            // ROUNDSS 0xb truncates the positive decoded RPM before multiplying
            // by 1472d9e70. This is not a direct inverse of byte quantization.
            float rpm=float(bytes[j])*39.2156867980957f;
            output.omega[j]=float(static_cast<int>(rpm))*.10471975803375244f;
            output.afterburner[j]=current.afterburner[j];
        }
    }
    return true;
}
}
