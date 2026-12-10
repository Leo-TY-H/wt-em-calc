'use strict';
// Run with node scripts/test_game_versions.cjs. No browser or network required.
const assert=require('node:assert/strict');
const {readFileSync}=require('node:fs');
const vm=require('node:vm');
const {test}=require('node:test');
const source=readFileSync(require('node:path').join(__dirname,'../app/versions.js'),'utf8');
const primary='2.60.0.35',latest='2.61.0.10';
const row=(id,available=true,data_build=id)=>({id,available,data_build});
const listing=()=>({default:primary,rules:'2.60',builds:[row('2.61.0.9'),row('2.62.0.1',false),row(primary),row(latest)]});
const response=(value,status=200)=>({ok:status>=200&&status<300,status,json:async()=>value});
function harness(value=listing(),handle=()=>response({aircraft:{},version:'meta'})){
  const calls=[];
  const context=vm.createContext({window:{EM_CONFIG:{apiBase:'https://api.test'}},performance:{now:()=>Date.now()},
    setTimeout:fn=>queueMicrotask(fn),fetch:async(url,options)=>{
      calls.push({url,options});
      return url.endsWith('/api/versions')?response(value):handle(url,options);
    }});
  vm.runInContext(source,context);
  return {g:context.window.GameVersions,calls};
}
test('newest built numeric version wins regardless of listing order; concurrent loads share one request',async()=>{
  const {g,calls}=harness();await Promise.all([g.load(),g.load(),g.load()]);
  assert.equal(calls.length,1);assert.equal(g.default,latest);
  assert.equal(g.url('/api/jobs'),'https://api.test/v/'+latest+'/api/jobs');
  assert.equal(g.url('/api/jobs',primary),'https://api.test/api/jobs');
  assert.equal(g.url('/api/jobs','2.61.0.9'),'https://api.test/v/2.61.0.9/api/jobs');
});
test('default and historical primary catalogs use their own servers',async()=>{
  const {g,calls}=harness();await g.load();
  assert.ok(await g.ensure());assert.ok(await g.ensure(primary));
  assert.ok(g.meta(primary));assert.equal(g.meta(),null);
  assert.equal(calls[1].url,'https://api.test/v/'+latest+'/api/meta');
  assert.equal(calls[2].url,'https://api.test/api/meta');
  await g.request('/api/jobs',{},primary);
  assert.equal(calls.at(-1).url,'https://api.test/api/jobs');
});
test('an idle default server starts again before retrying the calculation',async()=>{
  let running=true,failed=false;
  const {g,calls}=harness(listing(),url=>{
    if(url.endsWith('/start')){running=true;return response({});}
    if(url.endsWith('/api/meta'))return response({},running?200:503);
    if(!failed){failed=true;running=false;return response({},503);}
    return response({calculated:true});
  });
  await g.load();const result=await g.request('/api/jobs',{method:'POST'});
  assert.equal((await result.json()).calculated,true);
  assert.equal(calls.filter(c=>c.url.endsWith('/start')).length,1);
  assert.equal(calls.find(c=>c.url.endsWith('/start')).url,'https://api.test/api/versions/'+latest+'/start');
});
test('newest aliases share the canonical data server',async()=>{
  const data=listing();data.builds.find(b=>b.id===latest).data_build='2.61.0.9';
  const {g}=harness(data);await g.load();assert.equal(g.default,latest);
  assert.equal(g.url('/api/meta'),'https://api.test/v/2.61.0.9/api/meta');
  assert.equal(g.isDefault('2.61.0.9'),true);
});
test('newest alias of primary stays on the unversioned API',async()=>{
  const data=listing();data.builds.find(b=>b.id===latest).data_build=primary;
  const {g}=harness(data);await g.load();assert.equal(g.default,latest);
  assert.equal(g.url('/api/meta'),'https://api.test/api/meta');assert.equal(await g.ensure(),null);
});
test('explicit older selections stay separate from the new default in comparisons',async()=>{
  const {g}=harness();await g.load();
  const result=g.split({entries:[{id:'a',aircraft_id:'f16'},{id:'b',aircraft_id:'f16',version:primary},{id:'c',aircraft_id:'f16',version:latest}]});
  assert.equal(result.length,2);assert.equal(result[0].version,undefined);
  assert.equal(result[0].config.entries.length,2);assert.equal(result[1].version,primary);
});
test('local installations without a version list keep their ordinary API',async()=>{
  const {g}=harness({});await g.load();assert.equal(g.enabled(),false);
  assert.equal(g.url('/api/meta'),'https://api.test/api/meta');assert.equal(await g.ensure(),null);
});
test('a renamed missile file is one missile across builds',async()=>{
  const old={missiles:[{id:'x_old',name:'X',aircraft_ids:['a']}],aircraft:{}};
  const {g,calls}=harness(listing(),url=>response(url.endsWith('/api/missiles/meta')?old:{aircraft:{}}));await g.load();
  // The page's build lists the earlier file name; the older build only knows that one.
  const meta={missiles:[{id:'x_new',name:'X',former_ids:['x_old']},{id:'other',name:'Other'}],aircraft:{}};
  const key=g.missileRow(meta,'x_new','2.61.0.9');await g.rowsLoaded(meta);
  assert.equal(key,'x_new@2.61.0.9');assert.equal(g.missileId(meta,key),'x_old');assert.equal(g.missileId(meta,'x_new'),'x_new');
  assert.equal(meta.missiles.find(m=>m.id===key).base_id,'x_new');
  assert.equal(g.missileId(meta,g.freeRow(meta,key,[key])),'x_old');
  // The other way round: an open page still on the old name, a newer build that lists it as an earlier name.
  const {g:h}=harness(listing(),url=>response(url.endsWith('/api/missiles/meta')?{missiles:[{id:'x_new',name:'X',former_ids:['x_old']}],aircraft:{}}:{aircraft:{}}));await h.load();
  const stale={missiles:[{id:'x_old',name:'X'}],aircraft:{}},row=h.missileRow(stale,'x_old','2.61.0.9');await h.rowsLoaded(stale);
  assert.equal(h.missileId(stale,row),'x_new');
  // A build made before renames were recorded: its one entry of the same name is that missile.
  const unrecorded={missiles:[{id:'x_new',name:'X'}],aircraft:{}},plain=g.missileRow(unrecorded,'x_new','2.61.0.9');await g.rowsLoaded(unrecorded);
  assert.equal(g.missileId(unrecorded,plain),'x_old');
  // A missile that build has under no name is still reported.
  let problem=null;g.missileRow(meta,'other','2.61.0.9',error=>{problem=error;});await g.rowsLoaded(meta);
  assert.match(problem.message,/not in that build/);
  // What changed asks each build for the file under its own name.
  const container={dataset:{},hidden:true,innerHTML:'',replaceChildren(){}};
  await g.changes(container,[{id:'x_new',file:'x_new',kind:'missile',name:'X'},{id:'x_new',file:'x_old',kind:'missile',version:'2.61.0.9',name:'X'}]);
  const asked=calls.map(c=>c.url).filter(url=>url.includes('/api/build-values/'));
  assert.deepEqual(asked,['https://api.test/v/'+latest+'/api/build-values/missile/x_new','https://api.test/v/2.61.0.9/api/build-values/missile/x_old']);
});
test('the version list shows one history for a renamed file',async()=>{
  const {g}=harness();await g.load();
  const history={builds:['1','2','3','4'],missile:{x_old:{changes:[0,1],removed:2},x_new:{changes:[2,3]},gone:{changes:[0],removed:1},plain:{changes:[1]}},renames:{missile:{x_old:'x_new'}}};
  for(const name of ['x_new','x_old']){
    const track=g.fileTrack(history,'missile',name);
    assert.deepEqual([...track.changes],[0,1,2,3]);assert.deepEqual([...track.renamed],[2]);
    assert.ok([0,1,2,3].every(i=>track.spans.some(([from,to])=>i>=from&&(to==null||i<to))));
  }
  const gone=g.fileTrack(history,'missile','gone');
  assert.deepEqual([...gone.changes],[0]);assert.deepEqual([...gone.renamed],[]);assert.equal(gone.spans.some(([from,to])=>1>=from&&(to==null||1<to)),false);
  assert.deepEqual([...g.fileTrack(history,'missile','plain').changes],[1]);
  assert.equal(g.fileTrack(history,'missile','unknown'),null);assert.equal(g.fileTrack(null,'fm','a'),null);
  assert.deepEqual([...g.fileTrack({fm:{a:{changes:[0]}}},'fm','a').changes],[0]);
});
