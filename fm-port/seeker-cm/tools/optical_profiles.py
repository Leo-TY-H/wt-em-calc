"""Build current optical property packets with the original game loader.

The browser consumes the 184-byte loaded format already used by the modules.
Both scalar dispatch paths are retained, with exact inputs and dependencies.
No host sine/cosine/logarithm or outcome fitting is used.
"""
import argparse,gzip,hashlib,json,struct
from pathlib import Path
from common import ROOT,references,sha,BUILD,BINARY_SHA256
from optical_loader_oracle import OpticalLoaderOracle

def blocks(v,path=()):
 if isinstance(v,dict):
  for k,x in v.items():
   if k=='opticalSeeker' and isinstance(x,dict):yield path+(k,),x
   else:yield from blocks(x,path+(k,))
 elif isinstance(v,list):
  for i,x in enumerate(v):yield from blocks(x,path+(i,))

def main():
 ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--references',type=Path,required=True);ap.add_argument('--binary',type=Path,required=True);a=ap.parse_args()
 out=ROOT/'outputs/seeker-cm';_,Budget=references(a.references);budget=Budget(out,'current-optical-property-packets');oracle=OpticalLoaderOracle(a.references,a.binary)
 asset_manifest=json.loads((out/'installed-assets.json').read_text());gameplay=json.loads(gzip.decompress((out/'installed/config/gameplay.json.gz').read_bytes()))
 infrared=gameplay['targetSignature']['Optic']['InfraRed'];sensors=gameplay['sensorsConstants']
 globals_={'sun_mask':infrared.get('sunEmissionSourcesMask',sensors['sunInfraRedBrightnessSourcesMask']),
  'sun_brightness':infrared.get('sunEmissionMult',sensors['sunInfraRedBrightnessMult']),
  'reset_time':gameplay['seeker']['trackResetTimeMax']}
 work=[]
 for name,r in sorted(asset_manifest['assets'].items()):
  if not name.startswith('gamedata/weapons/rocketguns/'):continue
  raw=gzip.decompress((out/r['path']).read_bytes())
  if hashlib.sha256(raw).hexdigest()!=r['sha256']:raise ValueError('Retained asset changed')
  for path,config in blocks(json.loads(raw)):work.append((name,r,path,config))
 packet=bytearray();rows=[];failures=[];keys=set();pilot=None
 try:
  for name,r,path,config in work:
   row={'asset':name,'source_sha256':r['sha256'],'path':path,'offset':len(packet),'config_sha256':hashlib.sha256(json.dumps(config,sort_keys=True,separators=(',',':')).encode()).hexdigest()}
   try:
    sse=oracle.load(config,**globals_,dispatch=0);keys.update(oracle.reads);avx=oracle.load(config,**globals_,dispatch=1);keys.update(oracle.reads)
    row['dispatch_differences']=[{'offset':i,'sse':sse[i:i+4].hex(),'avx':avx[i:i+4].hex()} for i in range(0,184,4) if sse[i:i+4]!=avx[i:i+4]]
    packet.extend(sse);packet.extend(avx);row['status']='original_loader_output';rows.append(row)
   except Exception as exc:failures.append({'asset':name,'path':path,'cause':str(exc)[:600]})
   if pilot is None:
    pilot={'case':name,'packet_bytes_per_row':368,'summary_bytes':len(json.dumps(row).encode()),'projected_packet_bytes':368*len(work),'projected_summary_bytes':len(json.dumps(row).encode())*len(work)}
    if pilot['projected_summary_bytes']>850000 or pilot['projected_packet_bytes']>25000000:raise ValueError('Pilot exceeds output reserve')
   if (len(rows)+len(failures))%32==0:print(json.dumps({'processed':len(rows)+len(failures),'loaded':len(rows),'failures':len(failures)}),flush=True)
 finally:oracle.math.close()
 budget.write(out/'optical-properties.bin',lambda f:f.write(packet),kind='diagnostic')
 report={'binary_build':BUILD,'binary_sha256':BINARY_SHA256,'resource_version':asset_manifest['resource_version'],'record_bytes':184,'row_bytes':368,'dispatch_order':['SSE','AVX/FMA'],
  'globals':globals_,'global_provenance':{'sun_mask':'140e982c3..2d7 then 143654ac4..ad8','sun_brightness':'140e98229 then 1436549c0..9d4','reset_time':'1434eea15..a29; gameplay/seeker'},
  'scope':'Original property numeric loader with decoded key, name-table, formatting and allocation services. Raw BLK parsing/wrong-type conversions and actual game runtime initialization order remain separate evidence gates.',
  'loaded':len(rows),'found':len(work),'failures':failures,'profiles':rows,'pilot':pilot,'lookup_keys':sorted(keys),'original_code_sha256':oracle.hashes,'math_code_sha256':oracle.math.scalar_hashes,'math_calls':oracle.math.scalar_calls,
  'packet_sha256':hashlib.sha256(packet).hexdigest(),'sources':{str(p.relative_to(ROOT)):sha(p) for p in (Path(__file__),ROOT/'fm-port/seeker-cm/tools/optical_loader_oracle.py',ROOT/'fm-port/seeker-cm/tools/native_power_windows.py')},
  'status':'complete' if not failures and len(rows)==len(work) else 'incomplete'}
 budget.json(out/'optical-properties.json',report);print(json.dumps({'loaded':len(rows),'found':len(work),'failures':failures,'packet_bytes':len(packet),'dispatch_different_rows':sum(bool(r['dispatch_differences']) for r in rows)}));return max(budget.finish(),bool(failures))
if __name__=='__main__':raise SystemExit(main())
