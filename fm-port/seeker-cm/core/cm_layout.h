#pragma once
// Guest addresses of the core's objects. Keep equal to LAYOUT in tools/cm_unit_image.py,
// which fills them by running the game's own loaders.
namespace wt_cm_core { namespace layout {
using U64=unsigned long long;
enum : U64 {
    base=0x300000000ull,size=0x200000ull,        // one block: objects, stack, heap
    gun=0x300000000ull,params=0x300010000ull,    // 0x1000 apart, up to 16 dispensers
    fm=0x300030000ull,args=0x300040000ull,world=0x300042000ull,weapons=0x30004a000ull,
    owner=0x300020000ull,decoy=0x300054000ull,scene=0x300060000ull,
    thread=0x300080000ull,stack=0x300090000ull,stack_size=0x40000ull,
    heap=0x300100000ull,heap_size=0x100000ull,
    // scene of decoys
    captures_holder=scene+0x30,chunk=scene+0x70,time=scene+0xa0,
    rows=scene+0x100,active=scene+0x2100,
    // process globals written each tick
    publish_count=0x147b99888ull,shared_random=0x147b202b8ull,deferred_count=0x148037c04ull,
    // one launched decoy: 0x808 bytes, rounded up as the allocator does
    decoy_size=0x810
};
enum : unsigned {scene_capacity=1024,gun_capacity=16,page_capacity=48};
} }
