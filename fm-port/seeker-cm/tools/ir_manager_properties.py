"""Collect bounded full current optical/IR FlightProps, with native table regions."""
import argparse,gzip,hashlib,json,struct
from pathlib import Path
from common import ROOT,references,sha,BUILD,BINARY_SHA256
from ir_manager_properties_oracle import IrFlightPropertiesOracle
def main():
 ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--references',type=Path,required=True);ap.add_argument('--binary',type=Path,required=True);ap.add_argument('--pilot',action='store_true');a=ap.parse_args()
 out=ROOT/'outputs/seeker-cm';_,Budget=references(a.references);plan=json.loads((out/'connected-mechanisms-plan.json').read_text());ledger=json.loads((out/'.benchmark-output.json').read_text())
 if ledger['total_limit']!=plan['ceiling_bytes']:raise ValueError('Wait for retained-work ceiling')
 budget=Budget(out,'ir-flight-properties-pilot' if a.pilot else 'ir-flight-properties',limits={'summary':1000000,'diagnostic':25000000,'total':plan['ceiling_bytes']},reason=plan['purpose'])
 optical=json.loads((out/'optical-properties.json').read_text());optical_bytes=(out/'optical-properties.bin').read_bytes();assets=json.loads((out/'installed-assets.json').read_text())
 rows=[(i,row) for i,row in enumerate(optical['profiles']) if not a.pilot or Path(row['asset']).stem=='us_aim9m_sidewinder']
 if a.pilot and len(rows)!=1:raise ValueError('IR pilot identity')
 oracle=IrFlightPropertiesOracle(a.references,a.binary);packets=bytearray();blobs={};profiles=[];failures=[];keys=set();sites={};total_raw_bytes=0
 def retain(data):
  nonlocal total_raw_bytes
  digest=hashlib.sha256(data).hexdigest();identity=(digest,len(data));total_raw_bytes+=len(data)
  if identity not in blobs:
   if len(packets)+len(data)>12000000:raise ValueError('IR parent packet finite12 MB ceiling')
   blobs[identity]=len(packets);packets.extend(data)
  return {'offset':blobs[identity],'bytes':len(data),'sha256':digest}
 try:
  for index,row in rows:
   source=out/'installed'/Path(row['asset']).with_suffix('.json.gz');raw=gzip.decompress(source.read_bytes())
   if hashlib.sha256(raw).hexdigest()!=row['source_sha256']:raise ValueError('Current aircraft/missile asset identity changed')
   config=json.loads(raw)
   for key in row['path'][:-1]:config=config[key]
   variants=[];canonical=0x50000000+index*0x100000
   for dispatch in (0,1):
    try:
     image,regions=oracle.load_parent(config,optical['globals'],dispatch,canonical)
     expected=optical_bytes[row['offset']+dispatch*184:row['offset']+(dispatch+1)*184]
     if image[0x88:0x140]!=expected:raise ValueError('Parent inline optical packet differs from independently loaded current packet')
     packed_regions=[{'address':hex(canonical),'kind':'parent',**retain(image)}]
     for region in regions:
      packed_regions.append({'address':hex(region['address']),'kind':'vector','field_offset':region['field_offset'],'count':region['count'],'capacity':region['capacity'],'stride':region['stride'],**retain(region['data'])})
     variants.append({'dispatch':dispatch,'regions':packed_regions,'family':struct.unpack_from('<I',image,0x88)[0],'lock_mode':struct.unpack_from('<I',image,0x38)[0],
      'inertial':image[0x30],'inertial_required':image[0x31],'mandatory_designation':image[0x105],'has_second_head':image[0x13c],'loader_diagnostics':oracle.loader_diagnostics})
     keys.update(oracle.reads)
     for (site,key),count in oracle.lookup_sites.items():sites[(site,key)]=sites.get((site,key),0)+count
    except Exception as exc:
     failures.append({'asset':row['asset'],'dispatch':dispatch,'cause':type(exc).__name__+': '+str(exc),'rip':hex(oracle.m.reg_read(__import__('unicorn').x86_const.UC_X86_REG_RIP))})
   profiles.append({'asset':row['asset'],'source_sha256':row['source_sha256'],'parent_config_sha256':hashlib.sha256(json.dumps(config,sort_keys=True,separators=(',',':')).encode()).hexdigest(),'reference_identity':hex(canonical),'variants':variants})
 finally:oracle.math.close()
 if a.pilot and len(packets)*len(optical['profiles'])>12000000:raise ValueError('IR pilot projection exceeds finite ceiling')
 prefix='ir-flight-properties-pilot' if a.pilot else 'ir-flight-properties'
 if not budget.write(out/(prefix+'.bin'),lambda f:f.write(packets),kind='diagnostic'):raise ValueError('IR parent packets not retained')
 report={'status':'original_loader_output' if not failures else 'incomplete','binary_build':BUILD,'binary_sha256':BINARY_SHA256,'resource_version':assets['resource_version'],
  'parent_bytes':0x480,'dispatch_order':['SSE','AVX/FMA'],'profiles':profiles,'failures':failures,'packet_bytes':len(packets),'undeduplicated_packet_bytes':total_raw_bytes,'packet_sha256':hashlib.sha256(packets).hexdigest(),
  'globals':optical['globals'],'global_provenance':optical['global_provenance'],'allocator_identity':'0x5fff0000 (opaque supplied allocator; no numerical use)',
  'failure_history':[{'scope':'first AIM-9M pilot, both dispatches','rip':'0x146c70e80','cause':'Scratch scalar label incorrectly assumed asin and restricted inputs to [-1,1].','correction':'Removed the incorrect mathematical label after current instruction review; execute the original address-named scalar for finite inputs. Its exceptional helper is reached only for nonfinite inputs. Repeated pilot passed and replaced the owned preliminary outputs.'}],
  'source_namespace':'Each asset has a canonical1 MB address namespace. Region addresses are relocation identities, not emulated physical constants.',
  'lookup_keys':sorted(keys),'lookup_sites':[{'return_address':hex(site),'path':key,'count':count} for (site,key),count in sorted(sites.items())],
  'original_code_sha256':oracle.hashes,'scalar_math_sha256':oracle.math.scalar_hashes,'scalar_calls':oracle.math.scalar_calls,
  'scope':'Current original0x480 parent constructor andcomplete loader, two inline optical heads, launch tables, INS/orientation/autopilot/loft/propulsion. Explicitdecoded DataBlock andallocator services. Primary optical bytes must match independently loaded current packet. Runtime/release admission is separate.',
  'sources':{str(p.relative_to(ROOT)):sha(p) for p in (Path(__file__),Path(__file__).with_name('ir_manager_properties_oracle.py'),Path(__file__).with_name('radar_properties_oracle.py'),Path(__file__).with_name('optical_loader_oracle.py'))}}
 budget.json(out/(prefix+'.json'),report);print(json.dumps({'status':report['status'],'profiles':len(profiles),'variants':sum(len(p['variants']) for p in profiles),'packet_bytes':len(packets),'pilot_projected_bytes':len(packets)*len(optical['profiles']) if a.pilot else None,'failures':failures[:12]}));return max(budget.finish(),bool(failures))
if __name__=='__main__':raise SystemExit(main())
