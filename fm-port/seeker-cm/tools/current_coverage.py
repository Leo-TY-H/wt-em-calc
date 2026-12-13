"""Current installed definitions plus exact live fleet/catalogue scope.

Whole live mechanisms remain open until integration is established. Separate
component columns report proved boundaries without promoting whole aircraft or
missiles from a shared-kernel test.
"""
import argparse,csv,gzip,hashlib,io,json,struct,urllib.request
from pathlib import Path
from common import ROOT,references,sha,BUILD,BINARY_SHA256

def main():
 ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--live',type=Path,required=True);ap.add_argument('--references',type=Path,required=True);ap.add_argument('--meta-url',default='http://127.0.0.1:8799/api/missiles/meta');a=ap.parse_args()
 out=ROOT/'outputs/seeker-cm';_,Budget=references(a.references);budget=Budget(out,'current-coverage')
 units_path=a.live/'app/live/fm/units.json';units=json.loads(units_path.read_text())['units'];assets=json.loads((out/'installed-assets.json').read_text());profiles=json.loads((out/'optical-properties.json').read_text());packets=(out/'optical-properties.bin').read_bytes()
 if hashlib.sha256(packets).hexdigest()!=profiles['packet_sha256']:raise ValueError('Optical property packet identity')
 raw=urllib.request.urlopen(a.meta_url,timeout=10).read(1000001)
 if len(raw)>1000000:raise ValueError('Unexpected meta size')
 meta=json.loads(raw);live={r['id']:r for r in meta['missiles']}
 # Retain only the relevant catalogue and its source-response hash; full launch
 # timing/aircraft lists are outside this coverage table's role.
 catalogue={'source':a.meta_url,'response_sha256':hashlib.sha256(raw).hexdigest(),'profile_build':meta['profile_build'],'missiles':[{'id':r['id'],'name':r['name'],'family':r['family']} for r in meta['missiles']]}
 budget.json(out/'live-missile-catalogue.json',catalogue)
 optical={r['asset']:r for r in profiles['profiles']};fm=json.loads((out/'fm-input-audit.json').read_text());fm_rows={r['id']:r for r in fm['units']};rows=[]
 cm=json.loads((out/'cm-properties.json').read_text());cm_assets={r['asset'] for r in cm['profiles']}
 classification=json.loads((out/'classification-validation.json').read_text());radar=json.loads((out/'radar-frame-validation.json').read_text())
 if cm['status']!='complete' or classification['status']!='pass' or radar['status']!='pass':raise ValueError('Required component evidence is incomplete')
 release_reports=['weapon-validation.json','dispersion-validation.json','geometry-validation.json','emitter-frame-validation.json','launch-record-validation.json','request-validation.json','rocket-signature-validation.json','engine-observation-validation.json']
 for name in release_reports:
  if json.loads((out/name).read_text())['status']!='pass':raise ValueError('Incomplete release component: '+name)
 mounts=json.loads(gzip.decompress((out/'cm-catalogue.json.gz').read_bytes()));mount_rows={r['id']:r for r in mounts['aircraft']}
 frames=json.loads(gzip.decompress((out/'cm-loaded-emitter-frames.json.gz').read_bytes()))['models']
 motors=json.loads((out/'cm-motors.json').read_text());motor_assets={r['asset'] for r in motors['profiles']}
 if motors['status']!='complete':raise ValueError('Motor packet coverage incomplete')
 def row(kind,identity,name,scope,asset,family=''):
  r=assets['assets'].get(asset)
  return {'kind':kind,'id':identity,'name':name,'scope':scope,'family':family,'signature':'open','seeker':'open','countermeasures':'open',
   'loaded_properties':'open','signature_core':'open','optical_core':'open','radar_frame_core':'open','cm_property_loader':'open','cm_classification_core':'open','inventory_program_core':'open','weapon_state_core':'open','emitter_initial_frame':'open','launch_record_core':'open','cm_motor_loader':'open','rocket_source_core':'open','engine_observation_core':'open','fm_inputs':'open',
   'source':r['path'] if r else 'MISSING','source_sha256':r['sha256'] if r else '', 'gaps':''}
 for u in units:
  r=row('aircraft',u['id'],u['name'],'live_fleet','gamedata/flightmodels/'+u['id']+'.blk');inputs=fm_rows.get(u['id'],{})
  if inputs.get('status')=='available':r['fm_inputs']='modelled';r['signature_core']='verified' if inputs['inputs']['propeller_count']==0 else 'open'
  r['inventory_program_core']='verified';r['weapon_state_core']='verified';r['launch_record_core']='verified';r['engine_observation_core']='verified'
  if mount_rows.get(u['id'],{}).get('model') in frames:r['emitter_initial_frame']='verified'
  r['gaps']='Current wrapper/loaders and dynamic fields; selected loadout/controller; firing attachment and lifecycle; connected live/replay';rows.append(r)
 for asset,entry in sorted(assets['assets'].items()):
  if not asset.startswith('gamedata/weapons/rocketguns/'):continue
  identity=asset.removeprefix('gamedata/weapons/rocketguns/').removesuffix('.blk');doc=json.loads(gzip.decompress((out/entry['path']).read_bytes()));rocket=doc.get('rocket',{});g=rocket.get('guidance',{}) if isinstance(rocket,dict) else {}
  family=','.join(k for k in g if k.lower().endswith('seeker')) if isinstance(g,dict) else ''
  if not family and g:family='other_guidance'
  scope='live_missile' if identity in live else 'current_guided_definition' if g else 'other_rocket_or_countermeasure_definition'
  r=row('rocket_definition',identity,live.get(identity,{}).get('name',''),scope,asset,family);r['signature_core']='verified'
  if asset in optical:
   p=optical[asset];data=packets[p['offset']:p['offset']+184];r['loaded_properties']='modelled'
   signature_family=struct.unpack_from('<I',data)[0];scan=struct.unpack_from('<f',data,0x74)[0];half=struct.unpack_from('<f',data,0x38)[0]
   ordinary=signature_family==4 and data[0x54]!=1 and not data[0x70] and scan<=half
   r['optical_core']='verified' if ordinary else 'modelled';r['gaps']='World/environment and source composition; launcher/lock manager; decoy lifecycle/RNG; connected live/replay'
   if not ordinary:r['gaps']='Surface/grouping/scan or alternate signature family; '+r['gaps']
  elif family=='radarSeeker':r['radar_frame_core']='verified';r['gaps']='Current radar state/observation chain; launcher/datalink; decoys/RNG; connected live/replay'
  else:r['gaps']='Outside current optical core; source loader/wrapper/lifecycle; connected live/replay'
  if asset in cm_assets:
   r['cm_property_loader']='modelled';r['cm_classification_core']='verified';r['weapon_state_core']='verified';r['launch_record_core']='verified'
   r['gaps']='Selected loadout/controller; geometry cache and dynamic attachment; factory/motion/expiry and complete seed schedule; connected live/replay'
  if asset in motor_assets:r['cm_motor_loader']='modelled';r['rocket_source_core']='verified'
  rows.append(r)
 present={r['id'] for r in rows if r['kind']=='rocket_definition'}
 for identity,m in sorted(live.items()):
  if identity in present:continue
  r=row('live_missile',identity,m['name'],'live_missile','gamedata/weapons/rocketguns/'+identity+'.blk',m['family']);r['gaps']='Canonical live ID has no identical installed asset path; resolve alias without guessing';rows.append(r)
 if len({(r['kind'],r['id']) for r in rows})!=len(rows):raise ValueError('Duplicate coverage identity')
 buf=io.StringIO(newline='');writer=csv.DictWriter(buf,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows);encoded=buf.getvalue().encode()
 if len(encoded)>800000:raise ValueError('Coverage exceeds summary reserve; compact representation required')
 budget.write(out/'coverage-current.csv',lambda f:f.write(encoded),kind='summary')
 report={'binary_build':BUILD,'binary_sha256':BINARY_SHA256,'resource_version':assets['resource_version'],'aircraft':len(units),'live_missiles':len(live),'installed_rocket_definitions':len(present),'current_guided_definitions':sum(bool(r['family']) for r in rows if r['kind']=='rocket_definition'),
  'ordinary_optical_core_rows':sum(r['optical_core']=='verified' for r in rows),'radar_frame_core_rows':sum(r['radar_frame_core']=='verified' for r in rows),'cm_launcher_property_rows':len(cm_assets),'cm_projectile_options':cm['loaded'],'unresolved_live_aliases':sorted(set(live)-present),'whole_live_verified_rows':0,
  'status_meanings':{'open':'Required whole mechanism/integration remains incomplete','modelled':'Implementation or original-loader packet exists at the named component boundary','verified':'Shared numerical component compared with original current instructions in its documented domain; not a whole fleet engagement'},
  'column_boundaries':{'signature_core':'Non-propeller FM provider for aircraft; common loaded projectile provider for rocket definitions. Loaders/wrappers remain open.','optical_core':'Verified ordinary IR child/mode functions, including supplied solar source. Alternate families/surface/wide scan retain modelled child-only status.','radar_frame_core':'Shared finite numeric return frame only, not radar seeker lock/association/state machine','cm_property_loader':'Original signature constructor/loader outputs for the embedded projectile options, without geometry-cache binding or native loadout selection','cm_classification_core':'Shared finite-signature mixture weight classifier, not group selection or count consumption','inventory_program_core':'Shared counting and periodic scheduler/trigger leaves, not individual aircraft loadout or consumption','fm_inputs':'Read availability in initial existing FM snapshot; dynamic export parity is separate FM evidence','loaded_properties':'Original loader over supplied decoded DataBlock services; no independent raw parser certification'},
  'identity_rule':'Full path relative to rocketguns; basename-only identity initially collided for a nested delta_angle_rockets definition. Uniqueness check preserved; no rows dropped.',
  'input_sha256':{str(p):sha(p) for p in (units_path,out/'installed-assets.json',out/'optical-properties.json',out/'fm-input-audit.json',out/'live-missile-catalogue.json',out/'cm-properties.json',out/'classification-validation.json',out/'radar-frame-validation.json')},'csv_bytes':len(encoded)}
 report['column_boundaries'].update({'weapon_state_core':'Shared available count, delay, sequence/decrement, per-weapon seed, dispersion and admission/inline-queue components. Resolved services; parent CM controller and selected loadout remain open.','emitter_initial_frame':'Installed skeleton and current mount-loader frame, including native missing-name branch. Dynamic firing attachment remains open.','launch_record_core':'Current numeric default/common/Rocket record builders with resolved attachment/rate/surface inputs and absent auxiliary serialization; factory and global seed initialization remain open.'})
 report['input_sha256'].update({str(out/name):sha(out/name) for name in release_reports+['cm-catalogue.json.gz','cm-loaded-emitter-frames.json.gz']})
 report['column_boundaries'].update({'cm_motor_loader':'All embedded CM options loaded by the original current motor loader, fresh destination and explicit decoded DataBlock/TLS services; not a new C++ parser.','rocket_source_core':'Connected unguided Rocket/motor/common signature kernels using paired original signature/motor packets, supplied runtime flags/globals/attachment and thermal-disabled boundary; factory/movement/scene incomplete.','engine_observation_core':'Current complete raw/signed16/byte-cache selection; exact registry/cache logic and supplied mutex side effects. World-mode and synchronized producer binding remains open.'})
 report['input_sha256'][str(out/'cm-motors.json')]=sha(out/'cm-motors.json')
 report['initial_emitter_aircraft']=sum(r['kind']=='aircraft' and r['emitter_initial_frame']=='verified' for r in rows)
 budget.json(out/'coverage-current.json',report);print(json.dumps({k:v for k,v in report.items() if k not in ('status_meanings','column_boundaries','input_sha256')}));return budget.finish()
if __name__=='__main__':raise SystemExit(main())
