// cm-core.wasm: the C interface of the aircraft-side countermeasure core (cm_engine.h).
// Order of use: cm_buffer / cm_load, cm_gun for every dispenser, cm_start, then cm_step once
// per flight-model tick. Addresses passed in and out are offsets in this module's memory.
#include "cm_engine.h"
#include "gun_lowered.cpp"
static wt_cm_core::Engine engine;
static unsigned char input[1u<<20];
namespace wt_sensor { namespace gun_lift { bool service(Machine&,U64 target,U64 site){return engine.serve(target,site);} } }
using namespace wt_cm_core;
#define CM_EXPORT(name) extern "C" __attribute__((export_name(#name)))
// Once, before anything else. Referring to the constructors here also keeps the linker
// from running them again around every exported call.
extern "C" void __wasm_call_ctors();
CM_EXPORT(_initialize) void _initialize(){__wasm_call_ctors();}
// Buffer the host writes the jet image, a pose or a slider answer into.
CM_EXPORT(cm_buffer) unsigned char* cm_buffer(){return input;}
CM_EXPORT(cm_buffer_size) unsigned cm_buffer_size(){return sizeof input;}
// Jet image (.cmi) in the buffer. Returns the offset of its JSON tail, 0 on error.
CM_EXPORT(cm_load) unsigned cm_load(unsigned n){return n<=sizeof input?engine.load(input,n):0;}
// Load of a dispenser on a slider: value 0..maximum, flares (first set) from the left.
// Writes {first, second} as two ints to the buffer; returns 1, or 0 for a bad value.
CM_EXPORT(cm_slider) int cm_slider(int value,int maximum,int capacity){
    SliderLoad s;if(!slider_load(value,maximum,capacity,s))return 0;int out[2]={s.count[0],s.groups>1?s.count[1]:0};__builtin_memcpy(input,out,8);return 1;}
CM_EXPORT(cm_slider_default) int cm_slider_default(int maximum){return slider_default(maximum);}
// Dispenser `index` in image order. chaff_*: 0 flares, 1 chaff, 2 a fixed mix, per set.
CM_EXPORT(cm_gun) void cm_gun(unsigned index,unsigned flat,int first,int second,int chaff_first,int chaff_second){
    engine.set_gun(index,flat,first,second,static_cast<unsigned char>(chaff_first),static_cast<unsigned char>(chaff_second));}
CM_EXPORT(cm_start) void cm_start(unsigned shared_random,unsigned unit_id){engine.start(shared_random,unit_id,0.f);}
// One tick: the 88-byte pose (FM+1558 40 bytes, +15b0 24, +15e0 24) is in the buffer.
// key_bits: 1 flare key held, 2 chaff key held. Returns 0, or the code that stopped the run.
CM_EXPORT(cm_step) int cm_step(unsigned key_bits,double time){EnginePose p;__builtin_memcpy(&p,input,sizeof p);return engine.step(key_bits,p,float(time),time);}
// Live decoys as 60-byte rows (DecoyRow) in the buffer; returns how many.
CM_EXPORT(cm_scene) unsigned cm_scene(){return engine.scene(reinterpret_cast<DecoyRow*>(input),sizeof input/sizeof(DecoyRow));}
// Mass rows for the flight model's next refresh: 36 bytes per dispenser in the buffer, then
// the drag sum as a float. Returns the number of rows. Not part of the digest.
CM_EXPORT(cm_mass) unsigned cm_mass(){float drag;unsigned n=engine.mass_rows(input,drag);__builtin_memcpy(input+36*n,&drag,4);return n;}
CM_EXPORT(cm_remaining) int cm_remaining(unsigned gun,unsigned group){return engine.remaining(gun,group);}
CM_EXPORT(cm_digest) unsigned long long cm_digest(){return engine.digest();}
CM_EXPORT(cm_fault) unsigned long long cm_fault(){return engine.unknown?engine.unknown:engine.fault;}
