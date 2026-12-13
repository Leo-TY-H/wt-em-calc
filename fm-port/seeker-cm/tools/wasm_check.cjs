// Numerical check in Node and Chromium. Own ephemeral server; no site files edited.
const fs=require('node:fs'), http=require('node:http'), path=require('node:path');
const [wasmPath, fixturePath, expectedPath, playwrightPath]=process.argv.slice(2);
async function check(wasm, fixture, expected) {
  const ex=(await WebAssembly.instantiate(wasm,{})).instance.exports;
  const p=ex.wt_signature_properties(), q=ex.wt_signature_query(), r=ex.wt_signature_record();
  const heap=new Uint8Array(ex.memory.buffer);
  const stride=840+100, n=fixture.byteLength/stride, errors=[];
  let comparisons=0;
  for(let i=0;i<n;i++) {
    heap.set(fixture.subarray(i*stride,i*stride+840),p);
    heap.set(fixture.subarray(i*stride+840,(i+1)*stride),q);
    heap.fill(0xa5,r,r+60);
    const status=ex.wt_signature_evaluate();
    const wantedStatus=expected[i*64];
    let offset=-1;
    for(let j=0;j<60;j++) if(heap[r+j]!==expected[i*64+4+j]) {offset=j;break;}
    if(status!==wantedStatus || offset>=0) errors.push({case:i,status,wantedStatus,offset});
    comparisons++;
  }
  // New instance restart: replay all fixtures, not a fabricated game-state restart.
  return {comparisons,bytes:comparisons*60,errors:errors.slice(0,8),mismatches:errors.length};
}
(async()=>{
  const wasm=fs.readFileSync(wasmPath), fixture=fs.readFileSync(fixturePath), expected=fs.readFileSync(expectedPath);
  const node=await check(wasm,fixture,expected);
  const restart=await check(wasm,fixture,expected);
  const {chromium}=require(playwrightPath);
  const assets={'/module.wasm':wasm,'/fixtures.bin':fixture,'/expected.bin':expected};
  const server=http.createServer((req,res)=>{
    if(req.url==='/'){res.setHeader('Content-Type','text/html');res.end('<!doctype html><title>Signature numerical check</title>');return;}
    const data=assets[req.url];if(!data){res.writeHead(404);res.end();return;}
    res.setHeader('Content-Type','application/octet-stream');res.end(data);
  });
  await new Promise(resolve=>server.listen(0,'127.0.0.1',resolve));
  let browser;
  try {
    browser=await chromium.launch({headless:true});
    const page=await browser.newPage();
    await page.goto('http://127.0.0.1:'+server.address().port);
    const browserResult=await page.evaluate(async checkSource=>{
      const [w,f,e]=await Promise.all(['/module.wasm','/fixtures.bin','/expected.bin'].map(async u=>new Uint8Array(await (await fetch(u)).arrayBuffer())));
      const check=eval('('+checkSource+')');
      const first=await check(w,f,e), second=await check(w,f,e);
      // One isolated timing job, after correctness. Batched to exceed clock resolution.
      const ex=(await WebAssembly.instantiate(w,{})).instance.exports;
      const p=ex.wt_signature_properties(),q=ex.wt_signature_query(),heap=new Uint8Array(ex.memory.buffer);
      const timings=[];let calls=0;
      for(let batch=0;batch<320;batch++) {
        const i=batch%6144;
        heap.set(f.subarray(i*940,i*940+840),p);heap.set(f.subarray(i*940+840,(i+1)*940),q);
        const start=performance.now();
        for(let j=0;j<4096;j++)ex.wt_signature_evaluate();
        const elapsed=performance.now()-start;calls+=4096;
        if(batch>=32)timings.push(elapsed/4096);
      }
      timings.sort((a,b)=>a-b);
      const timing={scope:'isolated signature call; excludes FM, seekers, scene, rendering and host transfers',
        calls,warmup_batches:32,measured_batches:timings.length,batch_size:4096,
        median_ms:timings[Math.floor(timings.length/2)],p99_ms:timings[Math.ceil(timings.length*.99)-1],
        max_ms:timings[timings.length-1],full_tick_acceptance:false};
      return {first,restart:second,timing,userAgent:navigator.userAgent};
    },check.toString());
    console.log(JSON.stringify({node,restart,chromium:browserResult}));
    if([node,restart,browserResult.first,browserResult.second,browserResult.restart].filter(Boolean).some(x=>x.mismatches)) process.exitCode=1;
  } finally {if(browser)await browser.close();await new Promise(resolve=>server.close(resolve));}
})().catch(e=>{console.error(e.stack);process.exitCode=1;});
