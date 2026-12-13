// Full-fleet correctness comparison. No timing claims, files or large traces.
// The Python coordinator retains these bounded scalar rows via OutputBudget.
const fs=require('node:fs'),path=require('node:path'),crypto=require('node:crypto'),zlib=require('node:zlib');
const {pathToFileURL}=require('node:url');
const hash=b=>crypto.createHash('sha256').update(b).digest('hex');
const read=(dir,p)=>fs.readFileSync(path.join(dir,p));
const equal=(a,b)=>Buffer.from(a).equals(Buffer.from(b));
function checked(dir,row){const b=read(dir,row.path);if(b.length!==row.bytes||hash(b)!==row.sha256)throw Error('Input identity '+row.path);return b;}
async function main(){
 const [out,live,reference,baseline,buildName='fm-export-build.json']=process.argv.slice(2),assets=path.join(live,'app/live/fm');
 const manifest=JSON.parse(read(reference,'page/app/live/fm/manifest.json')),fleet=JSON.parse(read(reference,'page/app/live/fm/units.json'));
 const audit=JSON.parse(read(out,'fm-input-audit.json')),auditRows=new Map(audit.units.map(r=>[r.id,r]));
 const build=JSON.parse(read(out,buildName));if(build.status!=='built-feature-checked')throw Error('FM export build did not pass feature check');
 const moduleBytes=p=>{const b=fs.readFileSync(p);return p.endsWith('.gz')?zlib.gunzipSync(b,{maxOutputLength:8000000}):b;};
 const original=moduleBytes(baseline),changed=moduleBytes(path.join(out,build.module.path));
 if(hash(original)!==manifest.wasm.sha256||hash(changed)!==build.module.sha256)throw Error('Module identity');
 const modules=await Promise.all([original,changed].map(b=>WebAssembly.compile(b)));
 const base=zlib.gunzipSync(Buffer.concat(manifest.snapshot.parts.map(r=>checked(assets,r))),{maxOutputLength:manifest.snapshot.raw_bytes});
 if(base.length!==manifest.snapshot.raw_bytes||hash(base)!==manifest.snapshot.raw_sha256)throw Error('Base snapshot identity');
 const input=await import(pathToFileURL(path.join(reference,'page/app/live/fm-input.js')).href);
 const viewPath=path.join(reference,'page/app/live/fm-view.js');let viewStartArgs=null;
 if(fs.existsSync(viewPath)){const v=await import(pathToFileURL(viewPath).href);viewStartArgs=v.viewArgs(v.viewFromControls());}
 const frames=Buffer.alloc(48*88);
 for(let tick=0;tick<48;tick++){
  const o=tick*88;frames.writeUInt32LE(0x4e494d46,o);frames.writeUInt32LE(1,o+4);
  frames.writeInt32LE(tick<16?6:tick<32?-4:0,o+8);frames.writeInt32LE(tick<16?-2:tick<32?3:0,o+12);frames.writeInt32LE(tick===0?120:tick===40?-120:0,o+16);frames.writeUInt32LE(input.FM_DT_BITS,o+20);
  let mask=0;if(tick<12)mask|=1<<input.keyBit('KeyW');if(tick>=32&&tick<40)mask|=1<<input.keyBit('KeyA');
  const keys=input.keys8FromMask(mask);keys.forEach((v,i)=>frames.writeUInt32LE(v,o+24+4*i));frames.writeUInt32LE(input.fminFlags(tick>=16&&tick<32?1:0,null),o+56);
 }
 console.log(JSON.stringify({kind:'configuration',baseline_sha256:hash(original),module_sha256:hash(changed),base_sha256:hash(base),frames_hex:frames.toString('hex'),frames_sha256:hash(frames),ticks_per_unit:48,units:fleet.units.length,view_start_args:viewStartArgs}));
 const counters={sensor_samples:0,guest_reads:0,guest_bytes:0,root_calls:0,published_comparisons:0,full_state_comparisons:0};
 async function instance(mod,overlay,fuel){
  let trap=0;const ex=(await WebAssembly.instantiate(mod,{env:{fm_trap:c=>{trap=c>>>0;}}})).exports;
  const allocate=(n,b)=>{const p=ex.fm_alloc(n)>>>0;if(b)new Uint8Array(ex.memory.buffer,p,n).set(b);return p;};
  const sp=allocate(base.length,base);let h;
  if(overlay){const op=allocate(overlay.length,overlay);h=ex.fm_start_overlay(sp,base.length,op,overlay.length);}else h=ex.fm_start(sp,base.length);
  if(h!==1)throw Error('Snapshot start refused '+trap);
  if(ex.fm_set_fuel(h,fuel,1))throw Error('Fuel hook refused');
  if(viewStartArgs && (!ex.fm_set_view || ex.fm_set_view(h,...viewStartArgs)))throw Error('View hook refused');
  const rec=allocate(88),outs=allocate(302),target=allocate(80),row=allocate(176),roots=allocate(16),scratch=allocate(20000);
  const bytes=(p,n)=>Buffer.from(new Uint8Array(ex.memory.buffer,p,n));
  const sample=()=>{ex.fm_outs(outs);if(ex.fm_target(h,target))throw Error('fm_target failed');return Buffer.concat([bytes(outs,302),bytes(target,80)]);};
  const digest=()=>{if(ex.fm_digest_row(h,row))throw Error('Digest failed');return bytes(row,176);};
  const guest=(address,n)=>{if(n>20000)throw Error('Guest query exceeds allocated audit buffer');counters.guest_reads++;counters.guest_bytes+=n;if(ex.fm_sensor_read(h,address,scratch,n))throw Error('Guest read failed');return bytes(scratch,n);};
  return {ex,h,rec,roots,bytes,sample,digest,guest,step(frame){new Uint8Array(ex.memory.buffer,rec,88).set(frame);const rc=ex.fm_step_record(h,rec,88)>>>0;if(rc||trap)throw Error('FM step rc='+rc+' trap='+trap);}};
 }
 function sensor(v,expected,initial){
  counters.sensor_samples++;counters.root_calls++;if(v.ex.fm_sensor_roots(v.h,v.roots))throw Error('Sensor roots failed');const root=v.bytes(v.roots,16);const unit=root.readBigUInt64LE(0),fm=root.readBigUInt64LE(8);
  if(unit!==BigInt(expected.unit_address)||fm!==BigInt(expected.fm_address))throw Error('Guest roots differ from snapshot audit');
  const ptr=a=>v.guest(a,8).readBigUInt64LE(0),word=a=>v.guest(a,4).readUInt32LE(0),float=a=>v.guest(a,4).readFloatLE(0),owner=ptr(fm+0x55a0n),n=word(owner+0x25f78n);
  if(n!==expected.engine_count)throw Error('Engine count changed');const values=[];
  for(let i=0;i<n;i++){
   const engine=ptr(owner+0x25f80n+BigInt(i*8)),omega=float(engine+0x28n),afterburner=v.guest(engine+0xbcn,1)[0],pose=ptr(engine+8n),position=v.guest(pose+4n,12),axis=v.guest(pose+0x10n,12),nozzle_flag=v.guest(engine+0x12n,1)[0];
   if(initial&&(!Object.is(omega,expected.engines[i].omega)||afterburner!==expected.engines[i].afterburner))throw Error('Initial engine state differs');
   let nozzle_count=0,nozzle_positions=[];
   if(nozzle_flag===1){const nozzle=ptr(engine+0x328n);nozzle_count=word(nozzle);if(nozzle_count>128)throw Error('Unexpected nozzle count');const raw=[];for(let j=0;j<nozzle_count;j++){const b=v.guest(nozzle+0x2cn+BigInt(j*0x198),12);raw.push(b);nozzle_positions.push([0,4,8].map(k=>b.readFloatLE(k)));}if(initial&&hash(Buffer.concat(raw))!==expected.engines[i].nozzle_positions_sha256)throw Error('Initial nozzle positions differ');}
   const vector=b=>[0,4,8].map(k=>b.readFloatLE(k));
   if(initial&&(nozzle_flag!==expected.engines[i].nozzle_flag||!vector(position).every((x,j)=>Object.is(x,expected.engines[i].position[j]))||!vector(axis).every((x,j)=>Object.is(x,expected.engines[i].axis[j]))))throw Error('Initial engine geometry differs');
   values.push({omega,afterburner,position:vector(position),axis:vector(axis),nozzle_count,nozzle_positions});
  }
  const environment={altitude:v.guest(fm+0x1560n,8).readDoubleLE(0),longitudinal_speed:v.guest(fm+0x1618n,8).readDoubleLE(0),mach:float(fm+0x8464n),field_7530:float(fm+0x7530n),field_7558:float(fm+0x7558n)};
  if(initial&&(environment.altitude!==expected.altitude||environment.longitudinal_speed!==expected.longitudinal_speed||environment.mach!==expected.mach_8464))throw Error('Initial environment differs');
  if(initial&&(!Object.is(environment.field_7530,expected.field_7530)||!Object.is(environment.field_7558,expected.field_7558)))throw Error('Initial dimensional fields differ');
  return {environment,engines:values};
 }
 let units=0,ticks=0,failures=0;
 for(let index=0;index<fleet.units.length;index++){
  const u=fleet.units[index],r={kind:'unit',id:u.id,fuel_v:[300000,650000,1000000][index%3],ticks:0,status:'pass'};
  try{
   let overlay=null;if(u.overlay){overlay=zlib.gunzipSync(checked(assets,u.overlay),{maxOutputLength:u.overlay.raw_bytes});if(hash(overlay)!==u.overlay.raw_sha256)throw Error('Overlay raw identity');}
   let a=await instance(modules[0],overlay,r.fuel_v),b=await instance(modules[1],overlay,r.fuel_v),expected=auditRows.get(u.id).inputs;
   counters.published_comparisons++;if(!equal(a.sample(),b.sample()))throw Error('Initial published state mismatch');sensor(b,expected,true);
   for(let tick=0;tick<48;tick++){
    const frame=frames.subarray(tick*88,(tick+1)*88);a.step(frame);b.step(frame);sensor(b,expected,false);
    const left=a.sample(),right=b.sample();counters.published_comparisons++;if(!equal(left,right)){r.first_different_byte=left.findIndex((x,i)=>x!==right[i]);throw Error('Published state mismatch at tick '+(tick+1));}
    r.ticks++;ticks++;
   }
   const originalRow=a.digest(),before=b.digest();r.final_sensor=sensor(b,expected,false);const after=b.digest();
   counters.full_state_comparisons++;if(!equal(originalRow,before))throw Error('Final full-state row mismatch');counters.full_state_comparisons++;if(!equal(before,after))throw Error('Sensor reads changed full-state row');
   r.final_row=after.toString('hex');a.ex.fm_free(a.h);b.ex.fm_free(b.h);a=null;b=null;
  }catch(e){failures++;r.status='fail';r.cause=String(e).slice(0,1000);}
  units++;const serialized=JSON.stringify(r);console.log(serialized);
  if(index===0){const bytes=Buffer.byteLength(serialized),projected=bytes*fleet.units.length;console.log(JSON.stringify({kind:'pilot',unit:u.id,summary_bytes:bytes,projected_summary_bytes:projected}));if(projected>850000)throw Error('Pilot exceeds summary reserve; redesign before broad run');}
  if(global.gc)global.gc();
 }
 console.log(JSON.stringify({kind:'summary',units,ticks,...counters,failures,status:failures?'fail':'pass'}));if(failures)process.exitCode=1;
}
main().catch(e=>{console.error(String(e));process.exitCode=1;});
