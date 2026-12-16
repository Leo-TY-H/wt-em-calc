#pragma once
// Machine model for the lowered gun routines (tools/gun_lift.py). It is the model the
// radar ground kernel and the flat-ground terrain already use, with the few extra
// operations general integer code needs. Calls that leave the lowered set go through
// `service`, which the embedding program defines.
#include "../radar_observation_machine.h"
namespace wt_sensor { namespace gun_lift {
using namespace radar_lift;
// Defined by the embedding program. `target` is the game address called from `site`.
// Arguments are where the game's caller put them (m.g[1], [2], [8], [9]; then the stack
// from m.g[4]+0x20). Return false to stop the run (m.failed set for a dependency).
bool service(Machine& m,U64 target,U64 site);
// Generated: runs a lowered routine by its game address.
bool lowered(Machine& m,U64 target,bool& known);
bool is_lowered(U64 target);
// Address of the first block not entered because the run had already failed; the cause
// is in the block before it.
inline U64 stop_address=0;
// Guest address of the stand-in thread block; gs:[0x58] is read from it.
inline U64 thread_block=0x3002c0000ull;
inline bool stopped(U64 address){if(!stop_address)stop_address=address;return false;}
// A jump that leaves its routine: the target returns to this routine's caller.
inline bool tail(Machine& m,U64 target,U64 site){
    bool known=false;bool ok=lowered(m,target,known);if(known)return ok;
    if(!service(m,target,site))return false;
    m.pop();return !m.failed;
}
// DIV / IDIV r/m32 on EDX:EAX. A zero divisor or a quotient that does not fit faults.
inline bool divide(Machine& m,U64 divisor,bool is_signed){
    divisor&=0xffffffffull;U64 n=(m.reg(2,4,0)<<32)|m.reg(0,4,0);
    if(!divisor){m.failed=true;return false;}
    if(!is_signed){U64 q=n/divisor;if(q>0xffffffffull){m.failed=true;return false;}m.reg(0,4,0,q);m.reg(2,4,0,n%divisor);return true;}
    long long sn;__builtin_memcpy(&sn,&n,8);int low;unsigned d32=unsigned(divisor);__builtin_memcpy(&low,&d32,4);long long sd=low;
    long long q=sn/sd,r=sn%sd;if(q>2147483647ll || q<-2147483648ll){m.failed=true;return false;}
    m.reg(0,4,0,U64(q));m.reg(2,4,0,U64(r));return true;
}
inline U64 truncate_double(double v,unsigned width){
    if(width==4)return v>=-2147483648.0 && v<2147483648.0?U64(unsigned(int(v))):0x80000000ull;
    return v>=-9223372036854775808.0 && v<9223372036854775808.0?U64(static_cast<long long>(v)):0x8000000000000000ull;
}
inline U64 subtract_borrow(Machine& m,U64 a,U64 b,unsigned width){
    bool borrow=m.carry;U64 r=m.addsub(a,b,width,true);bool c=m.carry,o=m.overflow;
    if(borrow){r=m.addsub(r,1,width,true);m.carry=m.carry||c;m.overflow=m.overflow!=o;}
    return r;
}
inline U64 add_carry(Machine& m,U64 a,U64 b,unsigned width){
    bool carry=m.carry;U64 r=m.addsub(a,b,width,false);bool c=m.carry,o=m.overflow;
    if(carry){r=m.addsub(r,1,width,false);m.carry=m.carry||c;m.overflow=m.overflow!=o;}
    return r;
}
// REP STOSD with the direction flag clear.
inline bool store_dwords(Machine& m){for(U64 n=m.g[1];n;--n){m.write(m.g[7],m.g[0]&0xffffffffull,4);m.g[7]+=4;if(m.failed)return false;}m.g[1]=0;return true;}
// The C library's memset and memmove, byte by byte on the guest image.
inline bool fill_bytes(Machine& m,U64 to,U64 value,U64 n){for(U64 j=0;j<n;++j)m.write(to+j,value&255,1);return !m.failed;}
inline bool move_bytes(Machine& m,U64 to,U64 from,U64 n){
    if(to<=from || to>=from+n)for(U64 j=0;j<n;++j)m.write(to+j,m.read(from+j,1),1);
    else for(U64 j=n;j-->0;)m.write(to+j,m.read(from+j,1),1);
    return !m.failed;
}
inline double round_double(double v,unsigned mode){return mode==1?__builtin_floor(v):mode==2?__builtin_ceil(v):mode==3?__builtin_trunc(v):__builtin_nearbyint(v);}
inline void compare_double(Machine& m,double a,double b){bool unordered=!(a<=b || a>b);m.carry=unordered || a<b;m.zero=unordered || a==b;m.sign=false;m.overflow=false;}
inline U64 rotate_left(Machine& m,U64 value,U64 amount,unsigned width){
    unsigned bits=width*8,count=unsigned(amount)&(width==8?63u:31u);value&=Machine::mask(width);count%=bits;
    if(!count)return value;U64 r=((value<<count)|(value>>(bits-count)))&Machine::mask(width);m.carry=(r&1)!=0;return r;
}
} }
