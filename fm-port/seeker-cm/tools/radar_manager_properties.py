"""Bounded full current radar parent/controller packets with relocations."""
import argparse,gzip,hashlib,json,struct
from pathlib import Path
from common import ROOT,references,sha,BUILD,BINARY_SHA256
from radar_manager_properties_oracle import RadarFlightPropertiesOracle
def main():
 ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--references',type=Path,required=True);ap.add_argument('--binary',type=Path,required=True);ap.add_argument('--pilot',action='store_true');args=ap.parse_args();out=ROOT/'outputs/seeker-cm';_,Budget=references(args.references);plan=json.loads((out/'connected-mechanisms-plan.json').read_text());ledger=json.loads((out/'.benchmark-output.json').read_text())
 if ledger['total_limit']!=plan['ceiling_bytes']:raise ValueError('Wait for retained ceiling')
 budget=Budget(out,'radar-flight-properties-pilot' if args.pilot else 'radar-flight-properties',limits={'summary':1000000,'diagnostic':25000000,'total':plan['ceiling_bytes']},reason=plan['purpose']);radar=json.loads((out/'radar-properties.json').read_text());independent=(out/'radar-properties.bin').read_bytes();assets=json.loads((out/'installed-assets.json').read_text());rows=list(enumerate(radar['profiles']))
 if args.pilot:rows=([row for row in rows if 'aim120' in row[1]['asset'].lower().replace('_','')] or rows)[:1]
 if not rows:raise ValueError('No current radar parent inputs')
 oracle=RadarFlightPropertiesOracle(args.references,args.binary);packets=bytearray();blobs={};profiles=[];failures=[];sites={};keys=set();raw_bytes=0
 def retain(data):
  nonlocal raw_bytes
  digest=hashlib.sha256(data).hexdigest();identity=(digest,len(data));raw_bytes+=len(data)
  if identity not in blobs:
   if len(packets)+len(data)>12000000:raise ValueError('Radar parent finite12 MB ceiling')
   blobs[identity]=len(packets);packets.extend(data)
  return {'offset':blobs[identity],'bytes':len(data),'sha256':digest}
 try:
  for index,row in rows:
   info=assets['assets'][row['asset']];raw=gzip.decompress((out/info['path']).read_bytes())
   if hashlib.sha256(raw).hexdigest()!=row['source_sha256']:raise ValueError('Radar source asset identity')
   config=json.loads(raw)['rocket']['guidance'];canonical=0x70000000+index*0x100000;variants=[]
   for dispatch in (0,1):
    try:
     image,regions,names=oracle.load_parent(config,radar['globals'],dispatch,canonical);expected=independent[row['offset']+dispatch*0x408:row['offset']+(dispatch+1)*0x408]
     if image[0x80:0x488]!=expected:raise ValueError('Full parent radar block differs from independently loaded current0x408 image')
     stored=[{'kind':'parent','address':hex(canonical),**retain(image)}]
     for region in regions:stored.append({'kind':'vector','address':hex(region['address']),'field_offset':region['field_offset'],'count':region['count'],'capacity':region['capacity'],'stride':region['stride'],**retain(region['data'])})
     variants.append({'dispatch':dispatch,'regions':stored,'name_relocations':names,'semi_active':image[0x84],'inertial':image[0x2d],'datalink':image[0x48d],'loader_diagnostics':oracle.loader_diagnostics});keys.update(oracle.reads)
     for (site,key),count in oracle.lookup_sites.items():sites[(site,key)]=sites.get((site,key),0)+count
    except Exception as exc:
     from unicorn import x86_const as x
     failures.append({'asset':row['asset'],'dispatch':dispatch,'cause':type(exc).__name__+': '+str(exc),'rip':hex(oracle.m.reg_read(x.UC_X86_REG_RIP))})
   profiles.append({'asset':row['asset'],'source_sha256':row['source_sha256'],'parent_config_sha256':hashlib.sha256(json.dumps(config,sort_keys=True,separators=(',',':')).encode()).hexdigest(),'reference_identity':hex(canonical),'variants':variants})
 finally:oracle.math.close()
 if args.pilot and len(packets)*len(radar['profiles'])>12000000:raise ValueError('Radar parent pilot projection exceeds finite ceiling')
 prefix='radar-flight-properties-pilot' if args.pilot else 'radar-flight-properties'
 if not budget.write(out/(prefix+'.bin'),lambda stream:stream.write(packets),kind='diagnostic'):raise ValueError('Radar parent evidence not retained')
 report={'status':'original_loader_output_with_identity_relocations' if not failures else 'incomplete','binary_build':BUILD,'binary_sha256':BINARY_SHA256,'resource_version':assets['resource_version'],'parent_bytes':0x710,'profiles':profiles,'failures':failures,'packet_bytes':len(packets),'undeduplicated_packet_bytes':raw_bytes,'packet_sha256':hashlib.sha256(packets).hexdigest(),'globals':radar['globals'],'global_provenance':radar['global_provenance'],'source_name_symbols':oracle.source_symbols,'name_registry':'Global14805f008/14074c990 is supplied as explicit symbolic name-ID relocation; canonical tokens are not verified game numeric IDs. Relocate consistently with aircraft/source names before runtime use; preserve invalid-1.','allocator_identity':'0x5fff0000 opaque, no numerical use','lookup_keys':sorted(keys),'lookup_sites':[{'return_address':hex(site),'path':key,'count':count} for (site,key),count in sorted(sites.items())],'original_code_sha256':oracle.hashes,'scalar_math_sha256':oracle.math.scalar_hashes,'scalar_calls':oracle.math.scalar_calls,'scope':'Original current0x710 constructor145520410 and complete1455205b0 loader, inline radar0x408 equality, launch tables, INS488, orientation4a0, guidance4f0 and propulsion5f8 with out-of-line data. Named source identities and pointer addresses are explicit relocations.','sources':{str(path.relative_to(ROOT)):sha(path) for path in (Path(__file__),Path(__file__).with_name('radar_manager_properties_oracle.py'),Path(__file__).with_name('ir_manager_properties_oracle.py'))}}
 budget.json(out/(prefix+'.json'),report);print(json.dumps({'status':report['status'],'profiles':len(profiles),'variants':sum(len(row['variants']) for row in profiles),'packet_bytes':len(packets),'pilot_projected_bytes':len(packets)*len(radar['profiles']) if args.pilot else None,'failures':failures[:12]}));return max(budget.finish(),bool(failures))
if __name__=='__main__':raise SystemExit(main())
