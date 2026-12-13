"""Bounded current RocketProps extraction; a one-profile pilot precedes all24.

Geometry input is a separately retained104-byte original-loader packet, indexed
by asset and option path. No synthetic geometry or fitted defaults are accepted.
"""
import argparse,gzip,hashlib,json,sys
from pathlib import Path
from common import ROOT,references,sha
from cm_factory_properties_oracle import CmFactoryPropertiesOracle,SIZE

def main():
 parser=argparse.ArgumentParser();parser.add_argument('reference',type=Path);parser.add_argument('binary',type=Path)
 parser.add_argument('--geometry-manifest',type=Path,required=True);parser.add_argument('--limit',type=int,choices=(1,24),default=1)
 args=parser.parse_args();out=ROOT/'outputs/seeker-cm'
 plan=json.loads((out/'connected-mechanisms-plan.json').read_text());ledger=json.loads((out/'.benchmark-output.json').read_text())
 if plan['ceiling_bytes']!=150000000 or ledger['total_limit']!=150000000:raise ValueError('Shared retained ceiling must be restored before extraction')
 _,Budget=references(args.reference);budget=Budget(out,'cm-property-packets',limits={'summary':1000000,'diagnostic':25000000,'total':150000000},reason=plan['purpose'])
 manifest=json.loads(args.geometry_manifest.read_text());geometry_path=args.geometry_manifest.with_suffix('.bin');geometry_bytes=geometry_path.read_bytes()
 if hashlib.sha256(geometry_bytes).hexdigest()!=manifest['packet_sha256']:raise ValueError('Geometry packet hash')
 geometry_index={(r['asset'],tuple(r['path'])):r for r in manifest['profiles']}
 assets=json.loads((out/'installed-assets.json').read_text());catalogue=json.loads(gzip.decompress((out/'cm-catalogue.json.gz').read_bytes()))
 gameplay_info=assets['assets']['config/gameplay.blk'];gameplay_raw=gzip.decompress((out/gameplay_info['path']).read_bytes())
 if hashlib.sha256(gameplay_raw).hexdigest()!=gameplay_info['sha256']:raise ValueError('Gameplay settings hash')
 gameplay=json.loads(gameplay_raw);cookoff_default=gameplay.get('ammoCookOffThrustDeviation',.01)
 profiles=[]
 for asset,launcher in sorted(catalogue['launchers'].items()):
  info=assets['assets'][asset];raw=gzip.decompress((out/info['path']).read_bytes())
  if hashlib.sha256(raw).hexdigest()!=info['sha256']:raise ValueError('CM authored input hash')
  data=json.loads(raw)
  for option in launcher['options']:
   node=data
   for key in option['path']:node=node[key]
   profiles.append((asset,option['path'],node['rocket'],info['sha256']))
 if len(profiles)!=24:raise ValueError('Current CM option count changed; review extraction scope')
 report_path=out/'cm-rocket-properties.json';history=[];pilot=None
 if report_path.exists():
  old=json.loads(report_path.read_text());history=old.get('harness_history',[])
  pilot=old.get('pilot')
  if old.get('status')=='pilot_ready':pilot={'report_sha256':sha(report_path),'packet_sha256':old['packet_sha256'],'initialized_bytes':old['profiles'][0]['initialized_bytes'],'packet_and_mask_bytes':old['retained_bytes'],'summary_bytes':report_path.stat().st_size}
  if old.get('failures'):history.append({'sources':old.get('sources',{}),'failures':old['failures']})
  if old.get('status')=='complete_numeric_child' and not old.get('globals',{}).get('rcs_loader'):
   history.append({'sources':old.get('sources',{}),'superseded_packet_sha256':old['packet_sha256'],'cause':'Required14805f148/14c RCS globals were BSS-zero rather than original gameplay-loader values; all24 geometryRCS caches invalid. Recovered original140e98740..140e988a9 input loader; no fitted values.'})
 if len(history)>24:raise ValueError('Property pilot history cap; resolve harness before scaling')
 oracle=CmFactoryPropertiesOracle(args.reference,args.binary);packets=bytearray();masks=bytearray();rows=[];failures=[]
 try:
  for asset,path,config,input_hash in profiles[:args.limit]:
   try:
    record=geometry_index[(asset,tuple(path+['rocket']))]
    variants=[];first=None
    for dispatch in (0,1):
     variant=next(v for v in record['variants'] if v['dispatch']==dispatch);region=variant['regions'][0]
     if region['kind']!='geometry128' or region['bytes']!=128:raise ValueError('Original geometry region schema')
     offset=region['offset'];raw_geometry=geometry_bytes[offset:offset+128]
     if len(raw_geometry)!=128 or hashlib.sha256(raw_geometry).hexdigest()!=region['sha256']:raise ValueError('Geometry region identity')
     geometry=raw_geometry[:104];geometry_sha=hashlib.sha256(geometry).hexdigest()
     packet,mask,details=oracle.load_properties(config,geometry,asset+'#'+'/'.join(map(str,path)),cookoff_default,gameplay.get('sensorsConstants',{}),dispatch=dispatch)
     if first is not None and first[:2]==(packet,mask):packet_offset=variants[0]['offset']
     else:packet_offset=len(packets);packets.extend(packet);masks.extend(mask)
     variants.append({'dispatch':dispatch,'offset':packet_offset,'packet_sha256':hashlib.sha256(packet).hexdigest(),'initialized_bytes':sum(mask),'geometry_sha256':geometry_sha})
     if first is None:first=(packet,mask,details)
    row={'asset':asset,'path':path+['rocket'],'source_sha256':input_hash,**variants[0],'variants':variants,'dispatch_identical':variants[0]['offset']==variants[1]['offset'],**first[2]}
    # Detail cap enforced before serialization; these are required relocation
    # records. Exceeding it marks extraction incomplete rather than truncating.
    if len(json.dumps(row,separators=(',',':')).encode())>25000:raise ValueError('Property relocation record exceeds25KB per option')
    rows.append(row)
   except Exception as exc:
    failures.append({'asset':asset,'path':path,'cause':str(exc)[:600]})
    if args.limit==1:break
 finally:oracle.math.close()
 if len(packets)+len(masks)>24*SIZE*4:raise ValueError('Property packet cap')
 report={'status':'complete_numeric_child' if len(rows)==24 and not failures else ('pilot_ready' if len(rows)==1 and args.limit==1 and not failures else 'incomplete'),'requested':args.limit,'loaded':len(rows),'record_bytes':SIZE,'profiles':rows,'failures':failures,
  'packet_sha256':hashlib.sha256(packets).hexdigest(),'mask_sha256':hashlib.sha256(masks).hexdigest(),'original_code_sha256':oracle.hashes,'input_geometry_manifest':str(args.geometry_manifest),'input_geometry_manifest_sha256':sha(args.geometry_manifest),
  'scope':'Original full0xa80 constructor and common/specific numeric loader; decoded DataBlock, bounded allocation, logging and symbolic named-resource services supplied. Outer14140eaa0 render/model wrappers and process-native reference identities remain explicit boundaries. Unwritten allocation bytes are retained with a write mask and must not be treated as initialized values.',
  'globals':{'raw_mode35':0,'motor_mode_flags':0,'cookoff_default':cookoff_default,'cookoff_key':'config/gameplay.blk:ammoCookOffThrustDeviation','cookoff_loader':'140e9c6f4 ->140e9c6f9 ->gameparams+1da0','rcs_loader':'140e98740..140e988a9','rcs_globals_14805f148':getattr(oracle,'rcs_globals',b'').hex(),'gameplay_sha256':gameplay_info['sha256']},
  'resolved_harness_defects':['Initial added RIP-data mappings retained16 bytes and could truncate longer getter keys. Replaced with256-byte spans matching the existing loader harness before accepted dual-dispatch extraction. Earlier one-dispatch numeric-child packets are superseded.','Original RCS globals loader now executes; prior BSS-zero cache inputs were invalid.'],
  'retained_bytes':len(packets)+len(masks),'pilot':pilot,'harness_history':history,'sources':{str(p.relative_to(ROOT)):sha(p) for p in (Path(__file__),Path(__file__).with_name('cm_factory_properties_oracle.py'))}}
 if len(json.dumps(report,separators=(',',':')).encode())>900000:raise ValueError('Property summary cap')
 for name,payload in [('cm-rocket-properties.bin',packets),('cm-rocket-properties-mask.bin',masks)]:
  if not budget.write(out/name,lambda f,payload=payload:f.write(payload),kind='diagnostic'):raise ValueError('Required property evidence not retained')
 budget.json(out/'cm-rocket-properties.json',report)
 print(json.dumps({'status':report['status'],'loaded':len(rows),'retained_bytes':report['retained_bytes'],'failures':failures}))
 return max(budget.finish(),bool(failures))

if __name__=='__main__':raise SystemExit(main())
