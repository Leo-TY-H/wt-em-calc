"""Bounded current CM geometry/Cy, mass resource and auxiliary effect inputs."""
import argparse,gzip,hashlib,json,struct
from pathlib import Path
from common import ROOT,references,sha,BUILD,BINARY_SHA256
from ir_cm_inputs_oracle import IrCmInputsOracle
def main():
 ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--references',type=Path,required=True);ap.add_argument('--binary',type=Path,required=True);ap.add_argument('--pilot',action='store_true');ap.add_argument('--smoke-scale',type=float,required=True);ap.add_argument('--smoke-scale-provenance',required=True);a=ap.parse_args()
 out=ROOT/'outputs/seeker-cm';_,Budget=references(a.references);plan=json.loads((out/'connected-mechanisms-plan.json').read_text());ledger=json.loads((out/'.benchmark-output.json').read_text())
 if ledger['total_limit']!=plan['ceiling_bytes']:raise ValueError('Wait for retained work ceiling')
 budget=Budget(out,'ir-cm-inputs-pilot' if a.pilot else 'ir-cm-inputs',limits={'summary':1000000,'diagnostic':25000000,'total':plan['ceiling_bytes']},reason=plan['purpose'])
 catalogue=json.loads((out/'cm-properties.json').read_text());params_path=out/'installed/config/gameparams.json.gz';params=json.loads(gzip.decompress(params_path.read_bytes()));rows=list(enumerate(catalogue['profiles']));rows=rows[:1] if a.pilot else rows
 physmat_path=out/'ir-cm-inputs-physmat.json.gz';physmats=json.loads(gzip.decompress(physmat_path.read_bytes()))['PhysMats'];names=list(physmats)
 if not names or names[0]!='__DefaultParams' or any(not isinstance(v,dict) for v in physmats.values()):raise ValueError('Current native material child-order contract changed')
 materials=[{'name':name,'isWater':bool(physmats[name].get('isWater',False)),'isUnit':bool(physmats[name].get('isUnit',False))} for name in names[1:]]
 if len(materials)>256:raise ValueError('Current material input ceiling')
 oracle=IrCmInputsOracle(a.references,a.binary);settings=oracle.load_globals(params.get('shellBallisticsParams',{}));packets=bytearray();unique={};profiles=[];failures=[];keys=set(settings['keys']);sites=dict(settings['sites']);resource_refs=[]
 def retain(data):
  digest=hashlib.sha256(data).hexdigest();key=(digest,len(data))
  if key not in unique:
   if len(packets)+len(data)>1000000:raise ValueError('CM packet1 MB finite ceiling')
   unique[key]=len(packets);packets.extend(data)
  return {'offset':unique[key],'bytes':len(data),'sha256':digest}
 try:
  for index,row in rows:
   source=out/'installed'/Path(row['asset']).with_suffix('.json.gz');raw=gzip.decompress(source.read_bytes())
   if hashlib.sha256(raw).hexdigest()!=row['source_sha256']:raise ValueError('CM source identity changed')
   config=json.loads(raw)
   for key in row['path'][:-1]:config=config[key]
   if not isinstance(config.get('mass'),(int,float)) or not config['mass']>0:raise ValueError('CM nestedpositive-mass wrapper guard requires review')
   variants=[];canonical=0xa0000000+index*0x100000
   for dispatch in (0,1):
    try:
     images,regions=oracle.load_inputs(config,dispatch,canonical,a.smoke_scale,materials)
     loaded=[{'kind':kind,'address':hex(canonical+j*0x1000),**retain(image)} for j,(kind,image) in enumerate(zip(('geometry128','mass_resource72','auxiliary200'),images))]
     loaded.extend({'kind':'vector','owner':r['owner'],'field_offset':r['field_offset'],'address':hex(r['address']),'count':r['count'],'capacity':r['capacity'],'stride':r['stride'],**retain(r['data'])} for r in regions)
     variants.append({'dispatch':dispatch,'regions':loaded,'geometry_mass':struct.unpack_from('<f',images[0],4)[0],'mass_loader_value':struct.unpack_from('<f',images[1],4)[0],'smoke_shell':images[2][0x8c],'explosion_smoke':images[2][0xac],'effect_references':list(oracle.resource_calls),'ordnance_bank_membership':oracle.bank_membership,'diagnostics':list(oracle.loader_diagnostics)})
     keys.update(oracle.reads)
     for key,count in oracle.lookup_sites.items():sites[key]=sites.get(key,0)+count
    except Exception as exc:
     from unicorn import x86_const as x
     failures.append({'asset':row['asset'],'path':row['path'],'dispatch':dispatch,'cause':type(exc).__name__+': '+str(exc),'rip':hex(oracle.m.reg_read(x.UC_X86_REG_RIP))})
   profiles.append({'geometry_index':index,'asset':row['asset'],'path':row['path'][:-1],'source_sha256':row['source_sha256'],'canonical_identity':hex(canonical),'variants':variants})
 finally:oracle.math.close()
 prefix='ir-cm-inputs-pilot' if a.pilot else 'ir-cm-inputs'
 if a.pilot and len(packets)*len(catalogue['profiles'])>1000000:raise ValueError('CM pilotprojection exceeds finite ceiling')
 if not budget.write(out/(prefix+'.bin'),lambda f:f.write(packets),kind='diagnostic'):raise ValueError('CM loader packets not retained')
 report={'status':'original_loader_output' if not failures else 'incomplete','binary_build':BUILD,'binary_sha256':BINARY_SHA256,'resource_version':catalogue['resource_version'],'profiles':profiles,'failures':failures,'packet_bytes':len(packets),'packet_sha256':hashlib.sha256(packets).hexdigest(),'record_sizes':{'geometry':128,'copied_geometry_scalars':104,'mass_resource':72,'auxiliary':200},
  'global_loader':'1437db870 called140ea451a on gameparams.shellBallisticsParams','global_bytes_147b27710':settings['bytes'].hex(),'gameparams_sha256':sha(params_path),'gravity':{'address':'147b23cf0','bits':'411cf5c3','value':9.8100004196167,'provenance':'Current executable image; explicit initial flat-world value. No directRIPstore/LEA found in root audit; not asserted universal runtime value.'},
  'smoke_scale':a.smoke_scale,'smoke_scale_provenance':a.smoke_scale_provenance,'lookup_keys':sorted(keys),'lookup_sites':[{'return_address':hex(site),'path':key,'count':count} for (site,key),count in sorted(sites.items())],
  'materials':materials,'physmat_sha256':sha(physmat_path),'material_provenance':'1403708b4..8b9 sets count=PhysMats childCount-1;14037107f starts childindex1;1403711ea..1f5 choosesrecord[index-1];140371e80 readsisWater at140371f89/storef8e andisUnit at14037208d/store2092, bothdefaultfalse. Auxiliary consumes namesandthoseflags only.',
  'failure_history':[{'scope':'first CM pilot','rip':'0x140baed5d','cause':'Missing actual world+678 material table; no packets accepted.','correction':'Bind current86 physmat childnames/flags/order andexecute original ordnance-bank admission predicates. Contextscale was independentlycorrected froma differentgunbranch to current RocketGun1.0 beforeaccepted collection.'}],
  'effect_reference_contract':'Canonical0x60000000+ identities retain exact authored/default names from14154a9d0 lookups. They are semantic relocations, not asserted native session effect indices. Visual effect resource loader remains a separate binding.',
  'allocator_identity':'0x5fff0000 opaque allocation service','context_contract':'1413fdbf0 executes its populated+70 cache arm, supplied with the exact nested rocket block identified by the current installed CM path. Context+18 smoke-scale is explicit.',
  'padding_contract':'Fresh storage uses zero padding; original auxiliary initialization141405f5d..fed executes. Unwritten auxiliary padding bytes are not model state.',
  'registry_provenance':{'geometry':'147ba33c0/3428, loader1437dbb90 at141404bbf','mass':'147ba34f0/3558, loader1445fa130 at141405b13; registered geometry caliber/mass copied at141405b4c..5b5b','auxiliary':'147ba3620/3688, loader140bae480 at14140605f'},
  'scope':'Original geometry/global/Cy,72-byte mass loader andcomplete auxiliary200-byte loader plusfour effect vectors. Geometry mass override is inactive for current24 explicitlypositive nestedmass values. Raw mass-loader output retained separately from registry cross-copy; no outerbullet mass substitution.',
  'original_code_sha256':oracle.hashes,'scalar_math_sha256':oracle.math.scalar_hashes,'sources':{str(p.relative_to(ROOT)):sha(p) for p in (Path(__file__),Path(__file__).with_name('ir_cm_inputs_oracle.py'),Path(__file__).with_name('ir_manager_properties_oracle.py'))}}
 budget.json(out/(prefix+'.json'),report);print(json.dumps({'status':report['status'],'profiles':len(profiles),'variants':sum(len(p['variants']) for p in profiles),'packet_bytes':len(packets),'pilot_projection':len(packets)*len(catalogue['profiles']) if a.pilot else None,'failures':failures[:8]}));return max(budget.finish(),bool(failures))
if __name__=='__main__':raise SystemExit(main())
