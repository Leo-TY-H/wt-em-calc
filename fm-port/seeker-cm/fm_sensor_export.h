#pragma once
// Include from the page's FM adapter. Uses the existing runtime guest reader;
// neither this header nor the proposed adapter patch changes the FM runtime.
#include "rt.h"
#include "rt_internal.h"
#if defined(__wasm__)
#define WT_SENSOR_EXPORT(name) __attribute__((export_name(name)))
#else
#define WT_SENSOR_EXPORT(name)
#endif
// [unit, FM] guest addresses. This is the same FM lookup as fm_target in the
// supplied page adapter. These addresses are never host process addresses.
extern "C" WT_SENSOR_EXPORT("fm_sensor_roots") int fm_sensor_roots(int h,u64* out){
    if(!fm_state(h))return (int)rt_code(RT_T_State,2);
    if(g_session.trapped)return (int)rt_code(RT_T_State,3);
    out[0]=g_session.unit;out[1]=rd_u64(g_session.unit+0x3030);return 0;
}
// Exact guest bytes for the signature adapter's explicitly mapped fields and
// immutable tables. Caller supplies an allocated buffer of at least n bytes.
// Missing snapshot regions retain the runtime's memory-fault behavior; they
// must not be replaced with zeros, inferred temperatures or throttle proxies.
extern "C" WT_SENSOR_EXPORT("fm_sensor_read") int fm_sensor_read(int h,u64 address,u8* out,u32 n){
    if(!fm_state(h))return (int)rt_code(RT_T_State,2);
    if(g_session.trapped)return (int)rt_code(RT_T_State,3);
    mem_read(address,out,n);return 0;
}
#undef WT_SENSOR_EXPORT
