// Chromium smoke for the new FM exports, using the full-fleet Node results as
// exact final-state references. Covers one/two engines and the nine-nozzle case.
const fs=require('node:fs'),path=require('node:path'),http=require('node:http'),crypto=require('node:crypto'),zlib=require('node:zlib');
const hash=b=>crypto.createHash('sha256').update(b).digest('hex');
async function main(){
 const [out,live,source,playwright,buildName='fm-export-build.json',parityName='fm-export-parity.json']=process.argv.slice(2),root=path.join(live,'app/live/fm');
 const read=(dir,p)=>fs.readFileSync(path.join(dir,p)),reference=JSON.parse(read(out,parityName));if(reference.status!=='pass')throw Error('Full-fleet prerequisite');
 const manifest=JSON.parse(read(source,'page/app/live/fm/manifest.json')),fleet=JSON.parse(read(source,'page/app/live/fm/units.json')),audit=JSON.parse(read(out,'fm-input-audit.json'));
 const build=JSON.parse(read(out,buildName)),packed=read(out,build.module.path),module=build.module.path.endsWith('.gz')?zlib.gunzipSync(packed,{maxOutputLength:8000000}):packed;if(hash(module)!==build.module.sha256)throw Error('Module identity');
 const checked=r=>{const b=read(root,r.path);if(hash(b)!==r.sha256||b.length!==r.bytes)throw Error('Asset identity '+r.path);return b;};
 const base=zlib.gunzipSync(Buffer.concat(manifest.snapshot.parts.map(checked)),{maxOutputLength:manifest.snapshot.raw_bytes});if(hash(base)!==manifest.snapshot.raw_sha256)throw Error('Base identity');
 const selected=[audit.units.find(r=>r.inputs.engine_count===1&&r.inputs.engines.every(e=>e.nozzle_count===1)),audit.units.find(r=>r.inputs.engine_count===2),audit.units.find(r=>r.inputs.engines.some(e=>e.nozzle_count>1))];
 if(selected.some(x=>!x)||new Set(selected.map(x=>x.id)).size!==3)throw Error('Representative shape selection');
 const assets={'/module':module,'/base':base,'/frames':Buffer.from(reference.configuration.frames_hex,'hex')};
 for(const row of selected){const u=fleet.units.find(u=>u.id===row.id);if(u.overlay){const b=zlib.gunzipSync(checked(u.overlay),{maxOutputLength:u.overlay.raw_bytes});if(hash(b)!==u.overlay.raw_sha256)throw Error('Overlay raw identity');assets['/overlay/'+u.id]=b;}}
 const server=http.createServer((req,res)=>{res.setHeader('Cache-Control','no-store');if(assets[req.url])res.end(assets[req.url]);else if(req.url==='/')res.end('<!doctype html><title>FM export browser check</title>');else{res.statusCode=404;res.end();}});
 await new Promise(r=>server.listen(0,'127.0.0.1',r));let browser;const results=[];
 try{
  browser=await require(playwright).chromium.launch({headless:true});
  for(const selectedRow of selected){const expected=reference.units.find(r=>r.id===selectedRow.id),page=await browser.newPage();await page.goto('http://127.0.0.1:'+server.address().port);
   try{
    const result=await page.evaluate(async ({id,fuel,overlay,expected,viewStartArgs})=>{
     const get=async p=>new Uint8Array(await(await fetch(p)).arrayBuffer());const [wasm,base,frames,ov]=await Promise.all([get('/module'),get('/base'),get('/frames'),overlay?get('/overlay/'+id):null]);
     let trap=0;const ex=(await WebAssembly.instantiate(wasm,{env:{fm_trap:c=>{trap=c>>>0;}}})).instance.exports;
     const alloc=(n,b)=>{const p=ex.fm_alloc(n)>>>0;if(b)new Uint8Array(ex.memory.buffer,p,n).set(b);return p;};const sp=alloc(base.length,base);let h=ov?ex.fm_start_overlay(sp,base.length,alloc(ov.length,ov),ov.length):ex.fm_start(sp,base.length);
     if(h!==1||ex.fm_set_fuel(h,fuel,1))throw Error('FM load/fuel failed');const rec=alloc(88),roots=alloc(16),scratch=alloc(20000),row=alloc(176),target=alloc(80);let reads=0,bytes=0;
     if(viewStartArgs && (!ex.fm_set_view || ex.fm_set_view(h,...viewStartArgs)))throw Error('View hook refused');
     const view=(p,n)=>new DataView(ex.memory.buffer,p,n);const hex=(p,n)=>Array.from(new Uint8Array(ex.memory.buffer,p,n),b=>b.toString(16).padStart(2,'0')).join('');
     const guest=(a,n)=>{reads++;bytes+=n;if(ex.fm_sensor_read(h,a,scratch,n))throw Error('Guest read');return view(scratch,n);};
     const ptr=a=>guest(a,8).getBigUint64(0,true),word=a=>guest(a,4).getUint32(0,true),scalar=a=>guest(a,4).getFloat32(0,true),vector=a=>{const d=guest(a,12);return [0,4,8].map(i=>d.getFloat32(i,true));};
     function sample(){
      if(ex.fm_sensor_roots(h,roots))throw Error('Roots read');const fm=view(roots,16).getBigUint64(8,true),owner=ptr(fm+0x55a0n),count=word(owner+0x25f78n),engines=[];
      if(count!==expected.engines.length)throw Error('Engine count');
      for(let i=0;i<count;i++){
       const e=ptr(owner+0x25f80n+BigInt(i*8)),omega=scalar(e+0x28n),afterburner=guest(e+0xbcn,1).getUint8(0),pose=ptr(e+8n),position=vector(pose+4n),axis=vector(pose+0x10n),flag=guest(e+0x12n,1).getUint8(0);let nozzle_count=0,nozzle_positions=[];
       if(flag===1){const nozzle=ptr(e+0x328n);nozzle_count=word(nozzle);if(nozzle_count>128)throw Error('Nozzle count');for(let j=0;j<nozzle_count;j++)nozzle_positions.push(vector(nozzle+0x2cn+BigInt(j*0x198)));}
       engines.push({omega,afterburner,position,axis,nozzle_count,nozzle_positions});
      }
      return {environment:{altitude:guest(fm+0x1560n,8).getFloat64(0,true),longitudinal_speed:guest(fm+0x1618n,8).getFloat64(0,true),mach:scalar(fm+0x8464n),field_7530:scalar(fm+0x7530n),field_7558:scalar(fm+0x7558n)},engines};
     }
     const bad=ex.fm_target(0,target)>>>0;new Uint8Array(ex.memory.buffer,scratch,16).fill(165);const invalidRoot=ex.fm_sensor_roots(0,scratch)>>>0,invalidRead=ex.fm_sensor_read(0,0n,scratch,16)>>>0;
     if(!bad||invalidRoot!==bad||invalidRead!==bad||new Uint8Array(ex.memory.buffer,scratch,16).some(x=>x!==165))throw Error('Invalid handle behavior');
     sample();let ticks=0;
     for(let at=0;at<frames.length;at+=88){new Uint8Array(ex.memory.buffer,rec,88).set(frames.subarray(at,at+88));const rc=ex.fm_step_record(h,rec,88)>>>0;if(rc||trap)throw Error('FM step '+rc+' trap '+trap);sample();ticks++;}
     if(ex.fm_digest_row(h,row))throw Error('Final digest');const final_row=hex(row,176),sensor=sample();if(ex.fm_digest_row(h,row)||hex(row,176)!==final_row)throw Error('Read mutated model state');
     ex.fm_free(h);if((ex.fm_sensor_roots(h,roots)>>>0)!==bad)throw Error('Freed handle behavior');
     return {ticks,reads,bytes,final_row,sensor,invalid_handle_code:bad};
    },{id:selectedRow.id,fuel:expected.fuel_v,overlay:!!assets['/overlay/'+selectedRow.id],expected:expected.final_sensor,viewStartArgs:reference.configuration.view_start_args||null});
    if(result.final_row!==expected.final_row)throw Error('Chromium final full-state row differs from Node reference');
    if(JSON.stringify(result.sensor)!==JSON.stringify(expected.final_sensor))throw Error('Chromium exported numeric record differs from Node reference');
    results.push({id:selectedRow.id,status:'pass',ticks:result.ticks,reads:result.reads,bytes:result.bytes,final_row:result.final_row,invalid_handle_code:result.invalid_handle_code});
   }catch(e){results.push({id:selectedRow.id,status:'fail',cause:String(e)});}finally{await page.close();}
   console.log(JSON.stringify(results.at(-1)));
  }
 }finally{if(browser)await browser.close();await new Promise(r=>server.close(r));}
 const report={kind:'summary',cases:results.length,ticks:results.reduce((a,r)=>a+(r.ticks||0),0),failures:results.filter(r=>r.status!=='pass').length,module_sha256:hash(module),reference_scope:'Full-state row bytes plus exported numeric records; no performance or user-interface claim'};console.log(JSON.stringify(report));if(report.failures)process.exitCode=1;
}
main().catch(e=>{console.error(String(e));process.exitCode=1;});
