// Loadout pictures: the game's own pylon icons (app/loadout-icons, copied by scripts/sync_loadout_icons.py).
// decorate() runs after every render of the loadout dialog (app.js renderLoadoutEditor); a name without a
// picture leaves its cell as text only.
window.LoadoutIcons=(()=>{
  const image=name=>{
    const node=new Image();
    node.alt='';node.decoding='async';node.draggable=false;
    node.onerror=()=>node.remove();
    node.src=`./loadout-icons/${encodeURIComponent(name)}.webp`;
    return node;
  };
  const holder=(tag,className,name,title)=>{
    const node=document.createElement(tag);
    if(className)node.className=className;
    if(title)node.title=title;
    if(name)node.append(image(name));
    return node;
  };
  // One cell per pylon, left to right, as the game's preset row shows them.
  const strip=cells=>{
    const node=document.createElement('span');
    node.className='loadout-strip';
    node.append(...cells.map(([name,title])=>holder('i','',name,title)));
    return node;
  };
  function decorate(d){
    const info=d?.info;if(!info||!d.draft)return;
    const editor=info.editor;
    const option=(tier,id)=>id?editor?.tiers.find(t=>t.tier===+tier)?.options.find(o=>o.id===id):null;
    for(const button of document.querySelectorAll('#loadout-preset-list [data-preset]')){
      const id=button.dataset.preset,preset=info.presets.find(p=>p.id===id);
      let cells=null;
      if(id==='__custom'){
        if(editor&&d.draft.preset===null)cells=Array.from({length:editor.count},(_,tier)=>{const o=option(tier,d.draft.tiers[tier]);return [o?.icon,o?.label];});
      }else if(preset?.icons?.some(Boolean))cells=preset.icons.map((name,tier)=>[name,option(tier,preset.tiers?.[tier])?.label]);
      else if(preset&&editor&&Object.keys(preset.tiers||{}).length)
        cells=Array.from({length:editor.count},(_,tier)=>{const o=option(tier,preset.tiers[tier]);return [o?.icon,o?.label];});
      if(cells?.some(([name])=>name))button.append(strip(cells));
    }
    if(!editor)return;
    for(const button of document.querySelectorAll('#loadout-pylons [data-pylon]')){
      const o=option(button.dataset.pylon,d.draft.tiers[button.dataset.pylon]);
      button.querySelector('b')?.after(holder('i','loadout-pylon-icon',o?.icon));
    }
    for(const button of document.querySelectorAll('#loadout-options [data-option]'))
      button.prepend(holder('i','loadout-option-icon',option(d.pylon,button.dataset.option)?.icon));
  }
  return {decorate};
})();
