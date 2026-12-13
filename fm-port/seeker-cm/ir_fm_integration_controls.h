#pragma once
namespace wt_sensor {
//Current interface FM+4f38, vtable146d971b0. Memory must provide read8/write8;
//the guest implementation uses the existing runtime's checked accessors.
//Pending4268/426c reaches committed3388/338c through the original ee0-byte
//control snapshot copy. These methods read committed state and preserve caches.
template<class Memory> struct IrFmCountermeasureControls {
    Memory& memory;unsigned long long fm;
    unsigned char state_slot28(unsigned category){ //14326d8a0
        if(category>15)return static_cast<unsigned char>(category);
        return memory.read8(fm+0x3324+static_cast<unsigned long long>(category)*4)&1;
    }
    int count_slot30(unsigned category){ //14326d8c0
        return category>15?0:memory.read8(fm+0xa0f2+category);
    }
    void reset_slot38(unsigned category){ //14326d8e0: cache, not command clearing.
        if(category<=15)memory.write8(fm+0xa0f2+category,state_slot28(category));
    }
    unsigned char channel_state_slot78(unsigned channel){ //14326d9c0
        int signed_channel;__builtin_memcpy(&signed_channel,&channel,4);
        return memory.read8(fm+0x3388+static_cast<unsigned long long>(static_cast<long long>(signed_channel)*4))&1;
    }
    unsigned char channel_seen_slot80(unsigned channel){ //14326d9d0
        return memory.read8(fm+0xa108+channel);
    }
    void channel_reset_slot88(unsigned channel){ //14326d9e0
        memory.write8(fm+0xa108+channel,channel_state_slot78(channel));
    }
};
}
