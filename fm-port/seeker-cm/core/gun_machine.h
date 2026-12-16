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
// A vector register as one machine vector, for the registers of a running routine. Same
// values and operations as radar_lift::Vector, which stays the form between routines.
struct Vec {
    typedef float F __attribute__((vector_size(16)));typedef unsigned U __attribute__((vector_size(16)));
    typedef U64 Q __attribute__((vector_size(16)));typedef double D __attribute__((vector_size(16)));
    F a{0.f,0.f,0.f,0.f};
    WT_HOT static Vec from(F v){Vec r;r.a=v;return r;}
    WT_HOT static Vec of(unsigned x,unsigned y,unsigned z,unsigned w){U v={x,y,z,w};return from((F)v);}
    WT_HOT float f(unsigned j)const{return a[j];}WT_HOT void f(unsigned j,float v){a[j]=v;}
    WT_HOT unsigned u(unsigned j)const{return ((U)a)[j];}WT_HOT void u(unsigned j,unsigned v){U t=(U)a;t[j]=v;a=(F)t;}
    WT_HOT U64 q(unsigned j=0)const{return ((Q)a)[j];}WT_HOT void q(unsigned j,U64 v){Q t=(Q)a;t[j]=v;a=(F)t;}
    WT_HOT double d(unsigned j=0)const{return ((D)a)[j];}WT_HOT void d(unsigned j,double v){D t=(D)a;t[j]=v;a=(F)t;}
    WT_HOT static Vec load(const U8* p,unsigned n){
        Vec r;if(n==16){__builtin_memcpy(&r.a,p,16);return r;}
        if(n==8){U64 v;__builtin_memcpy(&v,p,8);Q t={v,0};return from((F)t);}
        unsigned v=0;__builtin_memcpy(&v,p,n);U t={v,0,0,0};return from((F)t);}
    WT_HOT void store(U8* p)const{__builtin_memcpy(p,&a,16);}
};
WT_HOT Vec narrow(const Vector& v){Vec r;__builtin_memcpy(&r.a,v.v,16);return r;}
WT_HOT Vec pick(Vec a,Vec b,Vec::U mask){return Vec::from((Vec::F)(((Vec::U)a.a&~mask)|((Vec::U)b.a&mask)));}  // b where the mask is set
WT_HOT Vec arithmetic(Vec a,Vec b,unsigned kind,bool packed){
    if(packed){
        if(kind<4){a.a=kind==0?a.a+b.a:kind==1?a.a-b.a:kind==2?a.a*b.a:a.a/b.a;return a;}
        return pick(b,a,kind==4?(Vec::U)(a.a<b.a):(Vec::U)(a.a>b.a));
    }
    float x=a.a[0],y=b.a[0];a.a[0]=kind==0?x+y:kind==1?x-y:kind==2?x*y:kind==3?x/y:kind==4?(x<y?x:y):(x>y?x:y);return a;
}
WT_HOT Vec bits(Vec a,Vec b,unsigned kind){Vec::U x=(Vec::U)a.a,y=(Vec::U)b.a;return Vec::from((Vec::F)(kind==0?x&y:kind==1?x|y:kind==2?x^y:~x&y));}
WT_HOT Vec blend(Vec a,Vec b,Vec mask){typedef int I __attribute__((vector_size(16)));return pick(a,b,(Vec::U)((I)mask.a>>31));}
WT_HOT Vec blend(Vec a,Vec b,unsigned m){Vec::U k={m&1?~0u:0u,m&2?~0u:0u,m&4?~0u:0u,m&8?~0u:0u};return pick(a,b,k);}
WT_HOT Vec scalar_compare(Vec a,Vec b,bool inclusive){a.u(0,(inclusive?a.f(0)<=b.f(0):a.f(0)<b.f(0))?~0u:0u);return a;}
WT_HOT Vec packed_equal(Vec a,Vec b){return Vec::from((Vec::F)((Vec::U)a.a==(Vec::U)b.a));}
WT_HOT Vec packed_subtract(Vec a,Vec b){return Vec::from((Vec::F)((Vec::U)a.a-(Vec::U)b.a));}
WT_HOT Vec packed_add(Vec a,Vec b){return Vec::from((Vec::F)((Vec::U)a.a+(Vec::U)b.a));}
WT_HOT Vec shuffle(Vec a,Vec b,unsigned c){return Vec::of(a.u(c&3),a.u((c>>2)&3),b.u((c>>4)&3),b.u((c>>6)&3));}
WT_HOT Vec shuffle_dwords(Vec a,unsigned c){return Vec::of(a.u(c&3),a.u((c>>2)&3),a.u((c>>4)&3),a.u((c>>6)&3));}
// Less frequent operations go through the checked form.
WT_HOT Vector widen(Vec a){Vector r;__builtin_memcpy(r.v,&a.a,16);return r;}
WT_HOT Vec packed_multiply(Vec a,Vec b){return narrow(packed_multiply(widen(a),widen(b)));}
WT_HOT Vec packed_shift_right(Vec a,U64 n){return narrow(packed_shift_right(widen(a),n));}
WT_HOT Vec packed_compare(Vec a,Vec b,unsigned kind){return narrow(packed_compare(widen(a),widen(b),kind));}
WT_HOT Vec insert(Vec a,Vec b,unsigned control,bool memory){return narrow(insert(widen(a),widen(b),control,memory));}
WT_HOT Vec signed_dwords_to_float(Vec a){return narrow(signed_dwords_to_float(widen(a)));}
WT_HOT Vec packed_integer(Vec a){return narrow(packed_integer(widen(a)));}
WT_HOT Vec rounded(Vec a,Vec b,unsigned mode,bool packed){return narrow(rounded(widen(a),widen(b),mode,packed));}
// The registers of one running routine, kept in locals so the compiler can hold them in
// its own registers. Memory goes to the shared machine; calls save and reload.
struct Fast : RegisterFile<Vec> {
    Machine& outer;U8* const near_data;const U64 near_base,near_size;
    explicit Fast(Machine& m):outer(m),near_data(m.near_data),near_base(m.near_base),near_size(m.near_size){
        load();
        if(!near(g[4]-0x4000) || !near(g[4]+0x1800))failed=true;   // the routine's frame and its caller's arguments
    }
    WT_HOT U8* frame(U64 offset)const{return near_data+unsigned(g[4]+offset-near_base);}
    WT_HOT U64 sread(U64 offset,unsigned n)const{U64 v=0;__builtin_memcpy(&v,frame(offset),n);return v;}
    WT_HOT Vec sreadv(U64 offset,unsigned n)const{return Vec::load(frame(offset),n);}
    WT_HOT void swrite(U64 offset,U64 v,unsigned n){__builtin_memcpy(frame(offset),&v,n);}
    WT_HOT void swritev(U64 offset,Vec v,unsigned n){if(n==16)v.store(frame(offset));else failed=true;}
    ~Fast(){save();}
    Fast(const Fast&)=delete;Fast& operator=(const Fast&)=delete;
    WT_HOT void save(){
        for(unsigned j=0;j<16;++j)outer.g[j]=g[j];
        for(unsigned j=0;j<16;++j)__builtin_memcpy(outer.x[j].v,&x[j].a,16);
        outer.carry=carry;outer.zero=zero;outer.sign=sign;outer.overflow=overflow;outer.failed=failed || outer.failed;
    }
    WT_HOT void load(){
        for(unsigned j=0;j<16;++j)g[j]=outer.g[j];
        for(unsigned j=0;j<16;++j)__builtin_memcpy(&x[j].a,outer.x[j].v,16);
        carry=outer.carry;zero=outer.zero;sign=outer.sign;overflow=outer.overflow;failed=outer.failed;
    }
    WT_HOT bool near(U64 a)const{return a-near_base<near_size;}
    WT_HOT U64 read(U64 a,unsigned n){if(near(a)){U64 v=0;__builtin_memcpy(&v,near_data+unsigned(a-near_base),n);return v;}return outer.read(a,n);}
    WT_HOT Vec readv(U64 a,unsigned n){return near(a)?Vec::load(near_data+unsigned(a-near_base),n):narrow(outer.readv(a,n));}
    WT_HOT void write(U64 a,U64 v,unsigned n){if(near(a))__builtin_memcpy(near_data+unsigned(a-near_base),&v,n);else outer.write(a,v,n);}
    WT_HOT void writev(U64 a,Vec v,unsigned n){if(near(a) && n==16)v.store(near_data+unsigned(a-near_base));else outer.writev(a,widen(v),n);}
    WT_HOT void push(U64 v){g[4]-=8;swrite(0,v,8);}WT_HOT U64 pop(){U64 v=sread(0,8);g[4]+=8;return v;}
    WT_HOT bool step(unsigned n){return !failed && outer.step(n);}
};
WT_HOT bool direct(Fast& m,bool(*routine)(Machine&)){m.save();bool ok=routine(m.outer);m.load();return ok;}
inline bool lowered(Fast& m,U64 target,bool& known){m.save();bool ok=lowered(m.outer,target,known);m.load();return ok;}
inline bool service(Fast& m,U64 target,U64 site){m.save();bool ok=service(m.outer,target,site);m.load();return ok;}
// A jump that leaves its routine: the target returns to this routine's caller.
inline bool tail(Machine& m,U64 target,U64 site){
    bool known=false;bool ok=lowered(m,target,known);if(known)return ok;
    if(!service(m,target,site))return false;
    m.pop();return !m.failed;
}
inline bool tail(Fast& m,U64 target,U64 site){m.save();bool ok=tail(m.outer,target,site);m.load();return ok;}
// DIV / IDIV r/m32 on EDX:EAX. A zero divisor or a quotient that does not fit faults.
template<class M> inline bool divide(M& m,U64 divisor,bool is_signed){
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
template<class M> inline U64 subtract_borrow(M& m,U64 a,U64 b,unsigned width){
    bool borrow=m.carry;U64 r=m.addsub(a,b,width,true);bool c=m.carry,o=m.overflow;
    if(borrow){r=m.addsub(r,1,width,true);m.carry=m.carry||c;m.overflow=m.overflow!=o;}
    return r;
}
template<class M> inline U64 add_carry(M& m,U64 a,U64 b,unsigned width){
    bool carry=m.carry;U64 r=m.addsub(a,b,width,false);bool c=m.carry,o=m.overflow;
    if(carry){r=m.addsub(r,1,width,false);m.carry=m.carry||c;m.overflow=m.overflow!=o;}
    return r;
}
// REP STOSD with the direction flag clear.
template<class M> inline bool store_dwords(M& m){for(U64 n=m.g[1];n;--n){m.write(m.g[7],m.g[0]&0xffffffffull,4);m.g[7]+=4;if(m.failed)return false;}m.g[1]=0;return true;}
// The C library's memset and memmove, byte by byte on the guest image.
inline bool fill_bytes(Machine& m,U64 to,U64 value,U64 n){for(U64 j=0;j<n;++j)m.write(to+j,value&255,1);return !m.failed;}
inline bool move_bytes(Machine& m,U64 to,U64 from,U64 n){
    if(to<=from || to>=from+n)for(U64 j=0;j<n;++j)m.write(to+j,m.read(from+j,1),1);
    else for(U64 j=n;j-->0;)m.write(to+j,m.read(from+j,1),1);
    return !m.failed;
}
inline double round_double(double v,unsigned mode){return mode==1?__builtin_floor(v):mode==2?__builtin_ceil(v):mode==3?__builtin_trunc(v):__builtin_nearbyint(v);}
template<class M> inline void compare_double(M& m,double a,double b){bool unordered=!(a<=b || a>b);m.carry=unordered || a<b;m.zero=unordered || a==b;m.sign=false;m.overflow=false;}
template<class M> inline U64 rotate_left(M& m,U64 value,U64 amount,unsigned width){
    unsigned bits=width*8,count=unsigned(amount)&(width==8?63u:31u);value&=Machine::mask(width);count%=bits;
    if(!count)return value;U64 r=((value<<count)|(value>>(bits-count)))&Machine::mask(width);m.carry=(r&1)!=0;return r;
}
} }
