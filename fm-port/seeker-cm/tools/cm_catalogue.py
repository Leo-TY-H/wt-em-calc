"""Catalogue authored CM mounts/options for every live aircraft, without guessing
the native selected loadout, cartridge conversion, inventory or emitter pose.
"""
import argparse,gzip,hashlib,json
from pathlib import Path
from common import ROOT,references,sha

def many(v):return v if isinstance(v,list) else [] if v is None else [v]
def first(v):return v[0] if isinstance(v,list) and v else v
def cm_entries(v,path=(),slot=None,preset=None):
 if isinstance(v,dict):
  if path and (path[-1]=='WeaponSlot' or len(path)>1 and path[-2]=='WeaponSlot'):slot=v.get('index',slot)
  if path and (path[-1]=='WeaponPreset' or len(path)>1 and path[-2]=='WeaponPreset'):preset=v.get('name',preset)
  if first(v.get('trigger'))=='countermeasures':yield {'path':path,'slot':slot,'preset':preset,'entry':v}
  for k,x in v.items():
   if isinstance(x,(dict,list)):yield from cm_entries(x,path+(k,),slot,preset)
 elif isinstance(v,list):
  for i,x in enumerate(v):yield from cm_entries(x,path+(i,),slot,preset)

def projectile_options(v,path=()):
 if isinstance(v,dict):
  for k,x in v.items():
   if k=='bullet':
    for i,bullet in enumerate(many(x)):
     if not isinstance(bullet,dict) or not isinstance(bullet.get('rocket'),dict):continue
     rocket=bullet['rocket'];keys=('caliber','length','WdK','CxK','CxAoA','CyK','distFromCmToStab','mass','massEnd','timeFire','force','timeLife','thrustDeviation','useStartSpeed','startSpeed','endSpeed','maxDistance','minDistance','maxDeltaAngle','maxDeltaAngleVertical','dragCx','precision','speedViscosity','signature','guidance')
     yield {'path':path+(k,i) if isinstance(x,list) else path+(k,),
      'bullet_fields':{a:bullet[a] for a in ('mass','bulletType','bulletName','isBulletBelt','reloadTime','allowHumanReload') if a in bullet},
      'rocket_fields':{a:rocket[a] for a in keys if a in rocket}}
   elif isinstance(x,(dict,list)):yield from projectile_options(x,path+(k,))
 elif isinstance(v,list):
  for i,x in enumerate(v):yield from projectile_options(x,path+(i,))

def main():
 ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--references',type=Path,required=True);ap.add_argument('--live',type=Path,required=True);a=ap.parse_args();out=ROOT/'outputs/seeker-cm';_,Budget=references(a.references);budget=Budget(out,'aircraft-cm-catalogue')
 assets=json.loads((out/'installed-assets.json').read_text());unit_path=a.live/'app/live/fm/units.json';units=json.loads(unit_path.read_text())['units'];launchers={};records=[];missing=set()
 def load(name):
  name=name.replace('\\','/').lower();info=assets['assets'].get(name)
  if not info or not info['retained']:missing.add(name);return None,None
  raw=gzip.decompress((out/info['path']).read_bytes())
  if hashlib.sha256(raw).hexdigest()!=info['sha256']:raise ValueError('Asset identity '+name)
  return json.loads(raw),info
 for u in units:
  name='gamedata/flightmodels/'+u['id']+'.blk';vehicle,info=load(name)
  if vehicle is None:records.append({'id':u['id'],'status':'open','cause':'Missing vehicle'});continue
  common=many(vehicle.get('commonWeapons',{}).get('Weapon'));common_pairs={(r.get('slot'),r.get('preset')) for r in common if isinstance(r,dict)}
  mounts=[]
  for m in cm_entries(vehicle):
   entry=m['entry'];m['common_assignment_match']=(m['slot'],m['preset']) in common_pairs
   weapon=first(entry.get('blk'));m['weapon_asset']=weapon.lower() if isinstance(weapon,str) else None
   if m['weapon_asset'] and m['weapon_asset'] not in launchers:
    d,r=load(m['weapon_asset'])
    if d is not None:
     keys=('cannon','weaponType','rocketGun','isBulletBelt','bullets','bulletsCluster','bulletsCartridge','shotFreq','shotFreqRndK','bEnablePause','reloadTime','maxDeltaAngle','maxDeltaAngleVertical','bUseHookAsRel','mass','recoilMultiplier')
     launchers[m['weapon_asset']]={'source_sha256':r['sha256'],'fields':{k:d[k] for k in keys if k in d},'options':list(projectile_options(d))}
   mounts.append(m)
  mods={k:v for k,v in vehicle.get('modifications',{}).items() if any(t in k.lower() for t in ('countermeasure','flare','chaff'))}
  presets=[r.get('blk') for r in many(vehicle.get('weapon_presets',{}).get('preset')) if isinstance(r,dict) and r.get('blk')]
  common_mounts=[m for m in mounts if m['common_assignment_match']]
  # This is a source counter only, never a native inventory total.
  authored=[m['entry'].get('bullets') for m in common_mounts]
  record={'id':u['id'],'source_sha256':info['sha256'],'model':vehicle.get('model'),'common_assignments':common,'mounts':mounts,'modification_entries':mods,'referenced_presets':presets,
   'authored_common_bullets_sum':sum(authored) if all(type(v)is int for v in authored) else None,
   'status':'authored_inputs_available' if mounts else 'open','native_effective_inventory':'UNVERIFIED','emitter_world_transforms':'UNVERIFIED'}
  records.append(record)
  if len(records)==1:
   projected=len(json.dumps(record).encode())*len(units)
   if projected>25000000:raise ValueError('Pilot exceeds bounded diagnostic reserve')
 global_mods,global_info=load('config/modifications.blk');modification_defaults={}
 def find_mods(v,path=()):
  if isinstance(v,dict):
   for k,x in v.items():
    if any(t in k.lower() for t in ('countermeasure','flare','chaff')):modification_defaults['/'.join(map(str,path+(k,)))]=x
    elif isinstance(x,(dict,list)):find_mods(x,path+(k,))
  elif isinstance(v,list):
   for i,x in enumerate(v):find_mods(x,path+(i,))
 if global_mods:find_mods(global_mods)
 data={'resource_version':assets['resource_version'],'aircraft':records,'launchers':launchers,'global_modification_entries':modification_defaults,
  'scope':'Authored CM mount and ammunition options only. Common references are matched by exact slot/preset names; selection/modifier application, cartridge and per-type counts require native loader/dispatcher evidence. No emitter positions or default mix are inferred.'}
 budget.json(out/'cm-catalogue.json.gz',data,kind='diagnostic')
 report={'aircraft':len(records),'with_authored_cm_mounts':sum(bool(r.get('mounts')) for r in records),'mount_entries':sum(len(r.get('mounts',[])) for r in records),'unique_launcher_assets':len(launchers),'projectile_options':sum(len(r['options']) for r in launchers.values()),'missing_inputs':sorted(missing),
  'units_without_direct_mounts':[r['id'] for r in records if not r.get('mounts')],'unverified':['Native fully-upgraded/default and custom selection','Flare/chaff counts from selected groups and cartridge rules','Emitter transforms and ejection order','Consumption/reload/automatic rearm','Whether and how CM consumption updates aircraft mass/inertia'],
  'unit_manifest_sha256':sha(unit_path),'asset_manifest_sha256':sha(out/'installed-assets.json'),'catalogue_sha256':sha(out/'cm-catalogue.json.gz'),'catalogue_bytes':(out/'cm-catalogue.json.gz').stat().st_size}
 budget.json(out/'cm-catalogue-summary.json',report);print(json.dumps(report));return budget.finish()
if __name__=='__main__':raise SystemExit(main())
