#pragma once
#include "radar_observation_gates.h"
#include "response_math.h"
namespace wt_sensor { namespace radar_lift {
using U64=unsigned long long;using U32=unsigned;using U8=unsigned char;
// Small operations of the generated code: inlined even into very large routines.
#define WT_HOT __attribute__((always_inline)) inline
struct Vector {
    U32 v[4]{};float f(unsigned j)const{float out;__builtin_memcpy(&out,v+j,4);return out;}void f(unsigned j,float value){__builtin_memcpy(v+j,&value,4);}
    U64 q(unsigned j=0)const{U64 out;__builtin_memcpy(&out,v+j*2,8);return out;}void q(unsigned j,U64 value){__builtin_memcpy(v+j*2,&value,8);}
    double d(unsigned j=0)const{double out;__builtin_memcpy(&out,v+j*2,8);return out;}void d(unsigned j,double value){__builtin_memcpy(v+j*2,&value,8);}
};
struct Region {U64 base;U8* data;U64 size;bool writable;bool zero=false;};
// Registers and flags with their arithmetic; no memory.
template<class V> struct RegisterFile {
    U64 g[16]{};V x[16];bool carry=false,zero=false,sign=false,overflow=false,failed=false;
    WT_HOT static U64 mask(unsigned width){return width==8?~U64(0):(U64(1)<<(width*8))-1;}
    WT_HOT U64 reg(unsigned r,unsigned width=8,unsigned shift=0)const{return (g[r]>>shift)&mask(width);}
    WT_HOT void reg(unsigned r,unsigned width,unsigned shift,U64 value){value&=mask(width);if(width==8 || width==4)g[r]=value;else{U64 bits=mask(width)<<shift;g[r]=(g[r]&~bits)|(value<<shift);}}
    WT_HOT void compare(U64 a,U64 b,unsigned width){a&=mask(width);b&=mask(width);U64 result=(a-b)&mask(width),bit=U64(1)<<(width*8-1);carry=a<b;zero=result==0;sign=(result&bit)!=0;overflow=((a^b)&(a^result)&bit)!=0;}
    WT_HOT void compare(float a,float b){bool unordered=!(a<=b || a>b);carry=unordered || a<b;zero=unordered || a==b;sign=false;overflow=false;}
    WT_HOT void logic(U64 value,unsigned width){carry=false;overflow=false;value&=mask(width);zero=value==0;sign=(value&(U64(1)<<(width*8-1)))!=0;}
    WT_HOT U64 addsub(U64 a,U64 b,unsigned width,bool subtract){a&=mask(width);b&=mask(width);U64 result=(subtract?a-b:a+b)&mask(width),bit=U64(1)<<(width*8-1);
        carry=subtract?a<b:result<a;zero=result==0;sign=(result&bit)!=0;overflow=((subtract?(a^b):~(a^b))&(a^result)&bit)!=0;return result;}
    WT_HOT U64 increment(U64 a,unsigned width,bool decrement){bool old_carry=carry;U64 out=addsub(a,1,width,decrement);carry=old_carry;return out;}
    WT_HOT U64 multiply(U64 a,U64 b,unsigned width){U64 maskbits=mask(width),bit=U64(1)<<(width*8-1);a&=maskbits;b&=maskbits;bool negative=((a^b)&bit)!=0;
        U64 left=(a&bit)?(-a)&maskbits:a,right=(b&bit)?(-b)&maskbits:b,limit=negative?bit:bit-1;
        carry=overflow=right && left>limit/right;return (a*b)&maskbits;
    }
    WT_HOT U64 shift(U64 value,U64 amount,unsigned width,bool left,bool arithmetic=false){
        value&=mask(width);unsigned count=unsigned(amount)&(width==8?63u:31u);if(!count)return value;
        unsigned bits=width*8;if(count>bits){failed=true;return 0;}
        carry=left?((value>>(bits-count))&1)!=0:((value>>(count-1))&1)!=0;
        U64 bit=U64(1)<<(bits-1),result=count==bits?0:left?(value<<count)&mask(width):value>>count;
        if(arithmetic && (value&bit))result|=count==bits?mask(width):(mask(width)^(mask(width)>>count));
        zero=result==0;sign=(result&bit)!=0;if(count==1)overflow=left?(sign!=carry):arithmetic?false:(value&bit)!=0;return result;
    }
};
using Registers=RegisterFile<Vector>;
struct Machine : Registers {
    bool fused=false;
    // Optional: one block that holds most of the memory, tried before the region list.
    U8* near_data=nullptr;U64 near_base=0,near_size=0;
    Region* regions=nullptr;unsigned region_count=0;U64 instructions=0,instruction_limit=0,missing=0;  // missing: first address no region holds
    U64 page_tag[16]{};unsigned page_region[16]{};
    U8* locate(U64 address,unsigned n,bool write){
        if(address-near_base<near_size)return near_data+unsigned(address-near_base);
        alignas(16) static const U8 zero_bytes[16]{};
        U64 page=address>>12;unsigned slot=unsigned(page^(page>>8))&15u,index=page_region[slot];
        if(page_tag[slot]==page && index<region_count){auto& r=regions[index];if(address>=r.base && address-r.base<=r.size && n<=r.size-(address-r.base)){
            if(write && (!r.writable || r.zero)){failed=true;return nullptr;}if(r.zero){if(n>16){failed=true;return nullptr;}return const_cast<U8*>(zero_bytes);}
            if(!r.data || address-r.base>0xffffffffull){failed=true;return nullptr;}return r.data+unsigned(address-r.base);}}
        for(unsigned j=0;j<region_count;++j){auto& r=regions[j];if(address>=r.base && address-r.base<=r.size && n<=r.size-(address-r.base)){
            if(write && (!r.writable || r.zero)){failed=true;return nullptr;}page_tag[slot]=page;page_region[slot]=j;if(r.zero){if(n>16){failed=true;return nullptr;}return const_cast<U8*>(zero_bytes);}
            if(!r.data || address-r.base>0xffffffffull){failed=true;return nullptr;}return r.data+unsigned(address-r.base);}}
        if(!failed)missing=address;failed=true;return nullptr;
    }
    U64 read(U64 address,unsigned n){U64 out=0;if(n>8){failed=true;return 0;}auto* p=locate(address,n,false);if(p)__builtin_memcpy(&out,p,n);return out;}
    Vector readv(U64 address,unsigned n){Vector out;if(n>16){failed=true;return out;}auto* p=locate(address,n,false);if(p)__builtin_memcpy(&out,p,n);return out;}
    void write(U64 address,U64 value,unsigned n){if(n>8){failed=true;return;}auto* p=locate(address,n,true);if(p)__builtin_memcpy(p,&value,n);}
    void writev(U64 address,Vector value,unsigned n){if(n>16){failed=true;return;}auto* p=locate(address,n,true);if(p)__builtin_memcpy(p,&value,n);}
    void push(U64 value){g[4]-=8;write(g[4],value,8);}U64 pop(){auto value=read(g[4],8);g[4]+=8;return value;}
    bool step(unsigned count){if(failed)return false;instructions+=count;if(instruction_limit && instructions>instruction_limit){failed=true;return false;}return true;}
};
WT_HOT Vector bits(Vector a,Vector b,unsigned kind){for(unsigned j=0;j<4;++j)a.v[j]=kind==0?a.v[j]&b.v[j]:kind==1?a.v[j]|b.v[j]:kind==2?a.v[j]^b.v[j]:(~a.v[j])&b.v[j];return a;}
WT_HOT Vector arithmetic(Vector a,Vector b,unsigned kind,bool packed){
    for(unsigned j=0;j<(packed?4u:1u);++j){float x=a.f(j),y=b.f(j),v=kind==0?x+y:kind==1?x-y:kind==2?x*y:kind==3?x/y:kind==4?smin(x,y):smax(x,y);a.f(j,v);}return a;
}
WT_HOT Vector blend(Vector a,Vector b,Vector mask){for(unsigned j=0;j<4;++j)if(mask.v[j]&0x80000000u)a.v[j]=b.v[j];return a;}
WT_HOT Vector blend(Vector a,Vector b,unsigned mask){for(unsigned j=0;j<4;++j)if(mask&(1u<<j))a.v[j]=b.v[j];return a;}
WT_HOT Vector scalar_compare(Vector a,Vector b,bool inclusive){a.v[0]=(inclusive?a.f(0)<=b.f(0):a.f(0)<b.f(0))?0xffffffffu:0;return a;}
WT_HOT Vector packed_equal(Vector a,Vector b){for(unsigned j=0;j<4;++j)a.v[j]=a.v[j]==b.v[j]?0xffffffffu:0;return a;}
WT_HOT Vector packed_subtract(Vector a,Vector b){for(unsigned j=0;j<4;++j)a.v[j]-=b.v[j];return a;}
WT_HOT Vector packed_add(Vector a,Vector b){for(unsigned j=0;j<4;++j)a.v[j]+=b.v[j];return a;}
WT_HOT Vector packed_multiply(Vector a,Vector b){for(unsigned j=0;j<4;++j)a.v[j]=unsigned(U64(a.v[j])*b.v[j]);return a;}
WT_HOT Vector packed_shift_right(Vector a,U64 count){for(unsigned j=0;j<4;++j)a.v[j]=count>=32?0:a.v[j]>>unsigned(count);return a;}
WT_HOT Vector packed_compare(Vector a,Vector b,unsigned kind){for(unsigned j=0;j<4;++j)a.v[j]=(kind==0?a.f(j)<b.f(j):kind==1?a.f(j)<=b.f(j):a.f(j)==b.f(j))?0xffffffffu:0;return a;}
WT_HOT Vector shuffle(Vector a,Vector b,unsigned control){return {{a.v[control&3],a.v[(control>>2)&3],b.v[(control>>4)&3],b.v[(control>>6)&3]}};}
WT_HOT Vector shuffle_dwords(Vector a,unsigned control){return {{a.v[control&3],a.v[(control>>2)&3],a.v[(control>>4)&3],a.v[(control>>6)&3]}};}
WT_HOT Vector insert(Vector a,Vector b,unsigned control,bool memory){a.v[(control>>4)&3]=b.v[memory?0:(control>>6)&3];for(unsigned j=0;j<4;++j)if(control&(1u<<j))a.v[j]=0;return a;}
WT_HOT double integer_double(U64 bits,unsigned width){bits&=Machine::mask(width);U64 sign=U64(1)<<(width*8-1);return bits&sign?-double((-bits)&Machine::mask(width)):double(bits);}
WT_HOT float integer_float(U64 bits,unsigned width){bits&=Machine::mask(width);U64 sign=U64(1)<<(width*8-1);return bits&sign?-float((-bits)&Machine::mask(width)):float(bits);}
WT_HOT U64 truncate_integer(float value,unsigned width){
    if(width==4)return value>=-2147483648.f && value<2147483648.f?unsigned(int(value)):0x80000000u;
    return value>=-9223372036854775808.f && value<9223372036854775808.f?U64(static_cast<long long>(value)):0x8000000000000000ull;
}
WT_HOT Vector signed_dwords_to_float(Vector a){for(unsigned j=0;j<4;++j)a.f(j,integer_float(a.v[j],4));return a;}
WT_HOT U64 extend_signed(U64 value,unsigned width){U64 bits=Machine::mask(width);value&=bits;return value&(U64(1)<<(width*8-1))?value|~bits:value;}
WT_HOT Vector packed_integer(Vector a){for(unsigned j=0;j<4;++j){float v=a.f(j);a.v[j]=v>=-2147483648.f && v<2147483648.f?unsigned(int(v)):0x80000000u;}return a;}
WT_HOT Vector rounded(Vector a,Vector b,unsigned mode,bool packed){for(unsigned j=0;j<(packed?4u:1u);++j){float v=b.f(j);a.f(j,mode==1?__builtin_floorf(v):mode==2?__builtin_ceilf(v):__builtin_truncf(v));}return a;}
inline bool gates(Machine& m){
    U64 query=m.g[1],result=m.g[2];U64 pointer=m.read(query+48,8);auto* property=m.locate(pointer,108,false);auto* data=m.locate(query,97,false);auto* destination=m.locate(result,16,true);if(!property || !data || !destination)return false;
    RadarGateProperties p;__builtin_memcpy(&p,property,108);float f[24];__builtin_memcpy(f,data,96);RadarGateSignal signal{};
    signal.distance={f[0],f[1],f[2],f[14],f[15],f[16]};signal.doppler={f[3],f[4],f[5],f[17],f[18],f[19]};
    signal.start_angles[0]=f[6];signal.start_angles[1]=f[7];signal.end_angles[0]=f[8];signal.end_angles[1]=f[9];signal.angular_width[0]=f[10];signal.angular_width[1]=f[11];signal.angular_window[0]=f[20];signal.angular_window[1]=f[21];signal.main_beam_speed=f[22];signal.elevation_sine=f[23];signal.use_reference=data[96]!=0;
    RadarGateResult out;__builtin_memcpy(&out,destination,16);auto status=radar_return_gates(p,signal,out);if(status==RadarGateStatus::math_dependency){m.failed=true;return false;}__builtin_memcpy(destination,&out,16);m.reg(0,1,0,status==RadarGateStatus::accepted);return true;
}
// Generated functions are emitted by tools/radar_observation_lift.py into the
// budgeted workstream directory. Every lowered instruction has its native VA.
// Missing memory/globals and unsupported calls are explicit failures. This
// consumer has no automatic zero globals, terrain, or reflectivity substitute.
bool sampled_ground(Machine&);bool ground_point_response(Machine&);
unsigned append_constants(Region*,unsigned);
} }
