const fs=require('node:fs'),http=require('node:http');
async function compare(w,f,e){
 const x=(await WebAssembly.instantiate(w,{})).instance.exports;
 const m=new Uint8Array(x.memory.buffer),p=x.thermal_input(),o=x.thermal_output();let count=0,fail=0;
 for(let i=0;i<f.length;i+=1156){m.set(f.subarray(i,i+1156),p);m.fill(165,o,o+60);
  const rc=x.thermal_evaluate();let wrong=rc!==e[count*64];
  for(let j=0;j<60;j++)wrong ||= m[o+j]!==e[count*64+4+j];
  if(wrong)fail++;count++;
 }return {cases:count,mismatches:fail};
}
(async()=>{
 const [dir,pw]=process.argv.slice(2),w=fs.readFileSync(dir+'/thermal.wasm'),f=fs.readFileSync(dir+'/thermal-fixtures.bin'),e=fs.readFileSync(dir+'/thermal-expected.bin');
 const node=await compare(w,f,e),assets={'/w':w,'/f':f,'/e':e};
 const s=http.createServer((req,res)=>res.end(assets[req.url]||'<!doctype html><title>Thermal check</title>'));
 await new Promise(r=>s.listen(0,'127.0.0.1',r));let browser;
 try{
  browser=await require(pw).chromium.launch({headless:true});let page=await browser.newPage();await page.goto('http://127.0.0.1:'+s.address().port);
  const chromium=await page.evaluate(async src=>{
   const data=await Promise.all(['/w','/f','/e'].map(async u=>new Uint8Array(await(await fetch(u)).arrayBuffer())));
   return await eval('('+src+')')(...data);
  },compare.toString());
  console.log(JSON.stringify({node,chromium}));if(node.mismatches||chromium.mismatches)process.exitCode=1;
 }finally{if(browser)await browser.close();await new Promise(r=>s.close(r));}
})().catch(e=>{console.error(e);process.exitCode=1;});
