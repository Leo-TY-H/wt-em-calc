const fs=require('node:fs'),http=require('node:http'),zlib=require('node:zlib');
function evidence(path){return fs.existsSync(path)?fs.readFileSync(path):zlib.gunzipSync(fs.readFileSync(path+'.gz'),{maxOutputLength:25000000});}
async function compare(w,f,e,stride,width){
 const x=(await WebAssembly.instantiate(w,{})).instance.exports;
 const m=new Uint8Array(x.memory.buffer),p=x.test_input(),o=x.test_output();let count=0,fail=0,first=[];
 for(let i=0;i<f.length;i+=stride){m.set(f.subarray(i,i+stride),p);m.fill(165,o,o+width);x.test_evaluate();
  for(let j=0;j<width;j++)if(m[o+j]!==e[count*width+j]){fail++;if(first.length<8)first.push({case:count,byte:j,actual:m[o+j],expected:e[count*width+j]});break;}count++;
 }return {cases:count,mismatches:fail,first};
}
(async()=>{
 const [dir,base,strideText,widthText,pw]=process.argv.slice(2),stride=Number(strideText),width=Number(widthText);
 const w=fs.readFileSync(dir+'/'+base+'.wasm'),f=evidence(dir+'/'+base+'-fixtures.bin'),e=evidence(dir+'/'+base+'-expected.bin');
 const node=await compare(w,f,e,stride,width),assets={'/w':w,'/f':f,'/e':e};
 const s=http.createServer((req,res)=>res.end(assets[req.url]||'<!doctype html><title>Component comparison</title>'));
 await new Promise(r=>s.listen(0,'127.0.0.1',r));let browser;
 try{
  browser=await require(pw).chromium.launch({headless:true});let page=await browser.newPage();await page.goto('http://127.0.0.1:'+s.address().port);
  const chromium=await page.evaluate(async ({src,stride,width})=>{
   const data=await Promise.all(['/w','/f','/e'].map(async u=>new Uint8Array(await(await fetch(u)).arrayBuffer())));
   return await eval('('+src+')')(...data,stride,width);
  },{src:compare.toString(),stride,width});
  console.log(JSON.stringify({node,chromium}));if(node.mismatches||chromium.mismatches)process.exitCode=1;
 }finally{if(browser)await browser.close();await new Promise(r=>s.close(r));}
})().catch(e=>{console.error(e);process.exitCode=1;});
