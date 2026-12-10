'use strict';
// Game version search (Leo, 2026-10-30): each aircraft and missile row picks its game build in its edit popup, and
// rows on different builds compare on one chart. /v/<build>/ selects immutable input data in the shared
// calculation service; all versions use the same solver release. Without a version list (a local copy)
// the calculators behave as they always did. The start fallback supports older service deployments.
window.GameVersions=(()=>{
  const base=String((window.EM_CONFIG||{}).apiBase||'').replace(/\/$/,'');
  const root=path=>base?base+path:'.'+path;
  const START_LIMIT_S=120,START_POLL_MS=400;
  let list=null,history=null,loading=null;
  const metas=new Map(),starts=new Map();

  const escapeHtml=s=>String(s).replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
  const enabled=()=>!!list;
  const build=version=>list?.builds.find(b=>b.id===version);
  // Identical builds share one server: the one holding their data.
  const server=version=>{const id=version||list?.default;return build(id)?.data_build||id;};
  const isDefault=version=>!version||!list||server(version)===server(list.default);
  // The user's default can be newer than the unversioned API's current dataset.
  const isPrimary=version=>!list||server(version)===server(list.primary);
  const url=(path,version)=>root(isPrimary(version)?path:`/v/${encodeURIComponent(server(version))}${path}`);
  const channelName={live:'Live',dev:'Dev'};
  const label=version=>{
    const id=version||list?.default;
    const channel=channelName[build(id)?.channel];
    return channel?`${id} · ${channel}`:id||'';
  };
  // A row whose build couldn't compile it keeps its last working data, and says from which build.
  const rowLabel=(version,row)=>label(version)+(row?.data_version_used?` · data from ${row.data_version_used}`:'');
  // The solver and compiler follow one game build; any other major is that build's data under those rules.
  const rulesNote=version=>{
    const id=version||list?.default;
    return list&&id&&id.split('.').slice(0,2).join('.')!==list.rules?`Calculated with ${list.rules} game rules`:'';
  };

  function load(){
    return loading??=(async()=>{try{
      const response=await fetch(root('/api/versions'));
      if(!response.ok)return null;
      const value=await response.json();
      if(value.builds?.length&&value.default){
        const newer=(a,b)=>{const x=a.split('.').map(Number),y=b.split('.').map(Number);
          for(let i=0;i<Math.max(x.length,y.length);i++){const d=(x[i]||0)-(y[i]||0);if(d)return d>0;}return false;};
        const latest=value.builds.filter(b=>b.available).reduce((best,b)=>!best||newer(b.id,best.id)?b:best,null);
        list={...value,primary:value.default,default:latest?.id||value.default};
      }
    }catch{list=null;}
    return list;
    })();
  }
  function loadHistory(){
    history??=fetch(root('/api/version-history')).then(r=>r.ok?r.json():null).catch(()=>null);
    return history;
  }
  // A file the game renamed is one item (version-history.json renames, old name to new): its names, the given one first.
  function fileNames(pairs,name){
    const names=[name];
    for(let grown=true;grown;){
      grown=false;
      for(const [old,next] of Object.entries(pairs||{}))for(const [a,b] of [[old,next],[next,old]])
        if(names.includes(a)&&!names.includes(b)){names.push(b);grown=true;}
    }
    return names;
  }
  // One history for all its names: the builds that have it under any name, where its file changed, and where it was only renamed.
  function fileTrack(value,kind,file){
    const pairs=value?.renames?.[kind]||{},names=fileNames(pairs,file),tracks=new Map(names.map(name=>[name,value?.[kind]?.[name]]).filter(([,row])=>row));
    if(!tracks.size)return null;
    const renamed=Object.entries(pairs).filter(([old,next])=>tracks.has(old)&&tracks.has(next)&&tracks.get(old).removed===tracks.get(next).changes[0]).map(([,next])=>tracks.get(next).changes[0]);
    return {changes:[...new Set([...tracks.values()].flatMap(row=>row.changes))].sort((a,b)=>a-b),
      spans:[...tracks.values()].map(row=>[row.changes[0],row.removed]),renamed};
  }
  // The meta of a build whose server has answered; null for the default build, which the page already holds.
  const meta=version=>isDefault(version)?null:metas.get(server(version))?.value||null;
  async function requestMeta(id){
    const response=await fetch(url('/api/meta',id));
    if([502,503,504].includes(response.status))throw Object.assign(new Error('Not running'),{starting:true});
    if(!response.ok)throw new Error(`Build ${id} did not answer (${response.status})`);
    return response.json();
  }
  // Resolves once the build's server answers, starting it if needed.
  function ensure(version){
    if(isPrimary(version)&&isDefault(version))return Promise.resolve(null);
    const id=server(version),known=metas.get(id);
    if(known)return known;
    const waiting=(async()=>{
      try{const value=await requestMeta(id);waiting.value=value;return value;}
      catch(cause){if(!cause.starting&&!(cause instanceof TypeError))throw cause;}
      const started=await fetch(root(`/api/versions/${encodeURIComponent(id)}/start`),{method:'POST'});
      if(!started.ok)throw new Error((await started.json().catch(()=>({}))).error||`Build ${id} cannot start`);
      const until=performance.now()+START_LIMIT_S*1000;
      while(performance.now()<until){
        await new Promise(resolve=>setTimeout(resolve,START_POLL_MS));
        try{const value=await requestMeta(id);waiting.value=value;return value;}
        catch(cause){if(!cause.starting&&!(cause instanceof TypeError))throw cause;}
      }
      throw new Error(`Build ${id} did not start in time. Please try again.`);
    })();
    metas.set(id,waiting);
    waiting.catch(()=>metas.delete(id));
    return waiting;
  }
  // A server stopped while idle has to be asked again.
  const forget=version=>metas.delete(server(version));
  // A request to a build's server: it starts the server if needed, and again if it was stopped while idle.
  async function request(path,options,version){
    if(isPrimary(version))return fetch(url(path,version),options);
    await ensure(version);
    let response=null;
    try{response=await fetch(url(path,version),options);}catch(cause){if(!(cause instanceof TypeError))throw cause;}
    if(response&&![502,503,504].includes(response.status))return response;
    forget(version);await ensure(version);
    return fetch(url(path,version),options);
  }

  // ---- The search in an edit popup --------------------------------------------------------
  // file: the row's flight model or missile file name; kind: 'fm' or 'missile'.
  function picker(container,{file,kind,current,onPick}){
    if(!list){container.hidden=true;container.replaceChildren();return;}
    container.hidden=false;
    const noun=kind==='missile'?'file':'FM';
    container.innerHTML=`<label class="field" for="version-search-box">Game version</label>
      <input id="version-search-box" class="version-search" type="search" placeholder="Search game versions…" aria-label="Search game versions" autocomplete="off">
      <label class="check-row version-changed"><input type="checkbox"> Only where its ${noun} changed</label>
      <div class="version-list" role="listbox" aria-label="Game versions"></div>
      <small class="version-note" role="status" aria-live="polite"></small>`;
    const search=container.querySelector('.version-search'),changed=container.querySelector('.version-changed input'),
      rows=container.querySelector('.version-list'),note=container.querySelector('.version-note');
    let track=null,order=new Map(),selected=current||list.default;
    const render=()=>{
      const query=search.value.trim(),only=changed.checked&&!!track;
      const index=id=>order.get(id);
      const present=b=>{
        if(!track)return true;
        const i=index(b.id);
        return track.spans.some(([from,to])=>i>=from&&(to==null||i<to));
      };
      const shown=list.builds.filter(b=>(!query||b.id.includes(query))&&(!only||track.changes.includes(index(b.id))));
      rows.innerHTML=shown.map(b=>{
        const moved=track?.changes.includes(index(b.id))&&index(b.id)>track.changes[0],inBuild=present(b),usable=b.available&&inBuild;
        const state=!b.available?'Not built yet':!inBuild?'Not in this build':moved?`${noun} ${track.renamed.includes(index(b.id))?'renamed':'changed'}`:'';
        return `<button type="button" class="version-row${b.id===selected?' selected':''}" role="option" aria-selected="${b.id===selected}" data-version="${escapeHtml(b.id)}"${usable?'':' disabled'}>
          <span>${escapeHtml(label(b.id))}</span><small>${escapeHtml(state)}</small><time>${escapeHtml(b.date)}</time></button>`;
      }).join('')||'<p class="hint">No matching game version.</p>';
    };
    const say=text=>{note.textContent=text;};
    const show=value=>{selected=value;say(rulesNote(value));render();};
    container.querySelector('.version-changed').hidden=true;
    show(selected);
    rows.querySelector('.selected')?.scrollIntoView({block:'nearest'});
    search.addEventListener('input',render);
    changed.addEventListener('change',render);
    rows.addEventListener('click',async event=>{
      const row=event.target.closest('[data-version]');
      if(!row||row.disabled||row.dataset.version===selected)return;
      const version=row.dataset.version,previous=selected;
      // The switch is immediate. onPick's string means the build turned out not to fit and the row went back.
      show(version);
      try{
        const result=await onPick(version===list.default?undefined:version);
        if(typeof result==='string'){show(previous);say(result);return;}
        if(result?.note)say(result.note);
      }catch(cause){show(previous);say(cause.message);}
    });
    loadHistory().then(value=>{
      track=fileTrack(value,kind,file);
      if(!track||!container.contains(rows))return;
      order=new Map(value.builds.map((id,i)=>[id,i]));
      container.querySelector('.version-changed').hidden=false;
      render();
    });
    return {show,say};
  }

  // ---- Rows on different builds ------------------------------------------------------------
  // One request per build, in row order. Each server only sees its own rows, and the version stays on this page.
  function split(config){
    const groups=new Map();
    for(const entry of config.entries){
      const key=isDefault(entry.version)?'':server(entry.version);
      if(!groups.has(key))groups.set(key,{version:key||undefined,entries:[]});
      groups.get(key).entries.push({id:entry.id,aircraft_id:entry.aircraft_id,settings:entry.settings});
    }
    return [...groups.values()].map(group=>({version:group.version,config:{...config,entries:group.entries,
      aircraft:[...new Set(group.entries.map(e=>e.aircraft_id))]}}));
  }
  // The chart of all finished builds, drawn as one result: rows back in their order, with their row colours and numbers.
  function merge(parts,rows,colors){
    const order=new Map(rows.map((row,index)=>[row.id,index]));
    const aircraft=parts.flatMap(part=>part.data.aircraft.map(a=>({...a,game_version:part.version}))).sort((a,b)=>order.get(a.id)-order.get(b.id));
    for(const a of aircraft){
      const index=order.get(a.id);
      if(index==null)continue;
      a.color=colors[index]||a.color;
      a.name=a.name.replace(/ · \d+( · |$)/,` · ${index+1}$1`);
      if(parts.length>1||!isDefault(a.game_version)){a.version_label=a.game_version||list.default;a.name+=` · ${a.version_label}`;}
    }
    const merged={...parts[0].data,aircraft,elapsed_s:parts.reduce((sum,part)=>sum+(part.data.elapsed_s||0),0)};
    if(parts.length>1){
      merged.speeds_kmh=[...new Set(parts.flatMap(part=>part.data.speeds_kmh||[]))].sort((x,y)=>x-y);
      merged.preview=parts.some(part=>part.data.preview);
      merged.calculation_stopped=parts.some(part=>part.data.calculation_stopped);
      for(const key of Object.keys(merged))if(key.startsWith('plot_max')&&Number.isFinite(merged[key]))
        merged[key]=Math.max(...parts.map(part=>part.data[key]??-Infinity));
    }
    return merged;
  }
  // ---- Missile rows ------------------------------------------------------------------------
  // A row on another build is its own entry in the page's missile list, keyed "id@build", so every lookup by key and
  // the page's comparison work unchanged; requests send the plain id to that build's server.
  // A further row of one missile on one build (its launcher can differ) gets its own entry the same way: "id@build~2".
  const baseMissile=key=>String(key).split(/[@~]/)[0];
  const missileVersion=key=>String(key).split('~')[0].split('@')[1];
  function freeRow(meta,key,taken){
    const plain=String(key).split('~')[0];
    if(!taken.includes(plain))return plain;
    let n=2;
    while(taken.includes(`${plain}~${n}`))n++;
    const next=`${plain}~${n}`,row=meta.missiles.find(m=>m.id===plain);
    if(!meta.missiles.some(m=>m.id===next))meta.missiles.push({...row,id:next,base_id:row.base_id||plain,base_name:row.base_name||row.name});
    return next;
  }
  const missileMetas=new Map();
  function missileMeta(version){
    const id=server(version);
    if(!missileMetas.has(id)){
      const loaded=ensure(version).then(async()=>{
        const response=await fetch(url('/api/missiles/meta',version));
        if(!response.ok)throw new Error(`Build ${id} did not answer (${response.status})`);
        return response.json();
      });
      missileMetas.set(id,loaded);
      loaded.catch(()=>missileMetas.delete(id));
    }
    return missileMetas.get(id);
  }
  // The row exists at once, from what the page knows of the missile; that build's own values replace them when they arrive.
  function missileRow(meta,base,version,onLoaded=()=>{}){
    if(isDefault(version))return base;
    const key=`${base}@${server(version)}`;
    if(meta.missiles.some(m=>m.id===key))return key;
    const row=meta.missiles.find(m=>m.id===base),entry={...row,id:key,base_id:base,base_name:row.name,name:`${row.name} · ${server(version)}`};
    meta.missiles.push(entry);
    entry.loading=missileMeta(version).then(other=>{
      // A build knows a renamed missile by the file name of its day; each list names a missile's earlier files.
      // Without such a record (a build made before renames were recorded), a list's one entry of the same name is that missile.
      const fresh=other.missiles.find(m=>m.id===base)||other.missiles.find(m=>(row.former_ids||[]).includes(m.id)||(m.former_ids||[]).includes(base))
        ||other.missiles.find(m=>m.name===row.name);
      if(!fresh)throw new Error('This missile is not in that build.');
      for(const item of meta.missiles)if(item.id===key||item.id.startsWith(key+'~'))
        Object.assign(item,fresh,{id:item.id,base_id:base,base_name:fresh.name,name:`${fresh.name} · ${server(version)}`,build_id:fresh.id});
      meta.aircraft={...other.aircraft,...meta.aircraft};
      onLoaded();
    }).catch(onLoaded);
    return key;
  }
  // The name a row's own build knows its missile by, for requests to that build.
  const missileId=(meta,key)=>meta?.missiles.find(m=>m.id===key)?.build_id||baseMissile(key);
  // Calculate waits for these: a launcher is checked against the build's own list.
  const rowsLoaded=meta=>Promise.all(meta.missiles.map(m=>m.loading));
  function versionDialog(){
    let dialog=document.getElementById('version-dialog');
    if(dialog)return dialog;
    dialog=document.createElement('dialog');dialog.id='version-dialog';dialog.className='entry-dialog';
    dialog.innerHTML=`<header class="entry-dialog-header"><div><span class="eyebrow"></span><h2></h2></div><button type="button" class="text-button" aria-label="Close">✕</button></header><div class="entry-dialog-body"><div class="version-picker"></div></div>`;
    dialog.querySelector('button').addEventListener('click',()=>dialog.close());
    dialog.addEventListener('click',event=>{if(event.target===dialog)dialog.close();});
    document.body.append(dialog);
    return dialog;
  }
  // onKey gets the row's new key; taken: the keys of all rows.
  function missileDialog({key,meta,color,taken,onKey,onLoaded}){
    const dialog=versionDialog(),base=baseMissile(key),row=meta.missiles.find(m=>m.id===key);
    dialog.querySelector('.eyebrow').textContent='MISSILE SETTINGS';
    dialog.querySelector('h2').textContent=row?.base_name||row?.name||base;
    dialog.style.setProperty('--entry-color',color);
    picker(dialog.querySelector('.version-picker'),{file:base,kind:'missile',current:missileVersion(key),onPick:version=>{
      onKey(freeRow(meta,missileRow(meta,base,version,onLoaded),taken.filter(other=>other!==key)));dialog.close();
    }});
    dialog.showModal();
  }
  // ---- What changed: the values that differ between builds of the same aircraft or missile ---
  // Values as the app reads them (an FM after its loader, so a reformatted file doesn't read as all changed).
  // Hidden by default: what can't change a chart (temperatures, autopilot, passport), and float round-off.
  const QUIET=/^(Autopilot|Passport)\b|\.Temperature\.|^Instructor\.MouseAim\b/;
  const valueCache=new Map();
  function values(kind,id,version){
    const key=`${kind}|${id}|${server(version||list.default)}`;
    if(!valueCache.has(key)){
      const loaded=fetch(url(`/api/build-values/${kind==='missile'?'missile':'aircraft'}/${encodeURIComponent(id)}`,version)).then(async response=>{
        if(!response.ok)throw new Error((await response.json().catch(()=>({}))).error||'Not available');
        return response.json();
      });
      valueCache.set(key,loaded);
      loaded.catch(()=>valueCache.delete(key));
    }
    return valueCache.get(key);
  }
  function leaves(value,prefix,out){
    if(Array.isArray(value))value.forEach((item,i)=>leaves(item,`${prefix}[${i}]`,out));
    else if(value&&typeof value==='object')for(const [key,item] of Object.entries(value))leaves(item,prefix?`${prefix}.${key}`:key,out);
    else out.set(prefix,value);
    return out;
  }
  const same=(a,b)=>a===b||typeof a==='number'&&typeof b==='number'&&Math.abs(a-b)<=1e-4*Math.max(Math.abs(a),Math.abs(b));
  const shownValue=v=>typeof v==='number'?String(+v.toPrecision(7)):String(v);
  function difference(a,b){
    const left=leaves(a,'',new Map()),right=leaves(b,'',new Map()),rows=[];let oneSided=0;
    for(const [key,value] of left){
      if(!right.has(key))oneSided++;
      else if(!same(value,right.get(key)))rows.push([key,value,right.get(key)]);
    }
    for(const key of right.keys())if(!left.has(key))oneSided++;
    return {rows,oneSided};
  }
  // rows: {id, kind ('fm' or 'missile'), version, name, file}, in row order. Each pair compares a row with the first row of its name.
  // file: the item's name in the row's own build, when a renamed file has another one there.
  async function changes(container,rows){
    const token=container.dataset.token=String(+(container.dataset.token||0)+1);
    const groups=new Map();
    if(list)for(const row of rows){
      const group=groups.get(row.kind+row.id)||[];
      if(!group.some(other=>server(other.version||list.default)===server(row.version||list.default)))group.push(row);
      groups.set(row.kind+row.id,group);
    }
    const pairs=[...groups.values()].filter(group=>group.length>1).flatMap(group=>group.slice(1).map(other=>[group[0],other]));
    container.hidden=!pairs.length;
    if(!pairs.length){container.replaceChildren();return;}
    container.innerHTML='<h2>What changed</h2><p class="hint">Comparing values…</p>';
    const sections=await Promise.all(pairs.map(async ([a,b])=>{
      const from=a.version||list.default,to=b.version||list.default;
      try{
        const {rows:found,oneSided}=difference(await values(a.kind,a.file||a.id,a.version),await values(b.kind,b.file||b.id,b.version));
        const quiet=found.filter(row=>QUIET.test(row[0])),loud=found.filter(row=>!QUIET.test(row[0]));
        const table=list_=>`<table><thead><tr><th>Value</th><th>${escapeHtml(from)}</th><th>${escapeHtml(to)}</th></tr></thead><tbody>${list_.map(([key,x,y])=>`<tr><td>${escapeHtml(key)}</td><td>${escapeHtml(shownValue(x))}</td><td>${escapeHtml(shownValue(y))}</td></tr>`).join('')}</tbody></table>`;
        const notes=[quiet.length?`${quiet.length} temperature, autopilot and passport values also differ.`:'',oneSided?`${oneSided} values exist in only one of the two.`:''].filter(Boolean).join(' ');
        return `<section><h3>${escapeHtml(a.name)} · ${escapeHtml(from)} to ${escapeHtml(to)}</h3>${loud.length?table(loud):'<p class="hint">No flight values differ.</p>'}${notes?`<p class="hint">${escapeHtml(notes)}</p>`:''}${quiet.length?`<details><summary>Show the other ${quiet.length}</summary>${table(quiet)}</details>`:''}</section>`;
      }catch(cause){return `<section><h3>${escapeHtml(a.name)}</h3><p class="hint">${escapeHtml(cause.message)}</p></section>`;}
    }));
    if(container.dataset.token===token)container.innerHTML='<h2>What changed</h2>'+sections.join('');
  }
  return {load,enabled,url,request,label,rowLabel,rulesNote,meta,ensure,forget,picker,split,merge,loadHistory,isDefault,fileTrack,baseMissile,missileVersion,missileId,freeRow,missileRow,rowsLoaded,missileDialog,changes,
    get default(){return list?.default;},get dev(){return list?.builds.find(b=>b.channel==='dev')?.id;}};
})();
