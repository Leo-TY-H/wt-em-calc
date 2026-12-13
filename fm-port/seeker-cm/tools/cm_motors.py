"""Retain original-loader motor packets for every current aircraft CM option."""
import gzip,hashlib,json,struct,sys
from pathlib import Path
from common import ROOT,references,sha
from motor_loader_oracle import MotorLoaderOracle

def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);out=ROOT/'outputs/seeker-cm';_,Budget=references(ref);budget=Budget(out,'cm-motor-packets')
 oracle=MotorLoaderOracle(ref,binary);assets=json.loads((out/'installed-assets.json').read_text());catalogue=json.loads(gzip.decompress((out/'cm-catalogue.json.gz').read_bytes()))
 rows=[];packets=bytearray();failures=[];keys=set();history=[]
 if (out/'cm-motors.json').exists():
  previous=json.loads((out/'cm-motors.json').read_text());history=previous.get('harness_history',[])
  if previous.get('failures'):
   causes={}
   for r in previous['failures']:causes[r['cause']]=causes.get(r['cause'],0)+1
   history.append({'previous_sources':previous['sources'],'failed_options':len(previous['failures']),'causes':causes,'loaded':previous['loaded']})
 try:
  for asset,launcher in sorted(catalogue['launchers'].items()):
   info=assets['assets'][asset];raw=gzip.decompress((out/info['path']).read_bytes())
   if hashlib.sha256(raw).hexdigest()!=info['sha256']:raise ValueError('Motor source identity')
   data=json.loads(raw)
   for option in launcher['options']:
    node=data
    for part in option['path']:node=node[part]
    rocket=node['rocket'];row={'asset':asset,'path':option['path']+['rocket'],'offset':len(packets),'source_sha256':info['sha256']}
    try:
     variants=[oracle.load_motors(rocket,mode) for mode in (0,4,8,12)];keys.update(oracle.reads)
     if len(set(variants))!=1:raise ValueError('CM motor packet depends on raw world mode flags; retain distinct profiles')
     packet=variants[0];row.update(status='original_loader_output',packet_sha256=hashlib.sha256(packet).hexdigest(),mode_flags=[0,4,8,12]);packets.extend(packet);rows.append(row)
    except Exception as exc:failures.append({'asset':asset,'path':option['path'],'cause':str(exc)[:700]})
 finally:oracle.math.close()
 if not budget.write(out/'cm-motors.bin',lambda f:f.write(packets),kind='diagnostic'):raise ValueError('CM motor packets not retained')
 gameplay_info=assets['assets']['config/gameplay.blk'];gameplay_raw=gzip.decompress((out/gameplay_info['path']).read_bytes())
 if hashlib.sha256(gameplay_raw).hexdigest()!=gameplay_info['sha256']:raise ValueError('Gameplay settings identity')
 gameplay=json.loads(gameplay_raw);settings={}
 for name,path,load,store,address,default,kind in (
  ('engine_mask',['sensorsConstants','rocketEngineInfraRedBrightnessSourcesMask'],'140e982b0','140e982b5','14805f0dc',4,'I'),
  ('engine_multiplier',['fmConstants','thrustKgsToInfraRedBrightness'],'14387f255','14387f25a','147b27880',1.,'f'),
  ('saclos_beacon_multiplier',['sensorsConstants','saclosMissileBeaconInfraRedBrightnessMult'],'140e9a283','140e9a288','147b2984c',.1,'f')):
  value=gameplay.get(path[0],{}).get(path[1],default);packed=struct.pack('<'+kind,value)
  settings[name]={'path':'/'.join(path),'value':struct.unpack('<'+kind,packed)[0],'bits':packed.hex(),'loader_call':load,'store':store,'global':address,'source':'config/gameplay.blk','source_sha256':gameplay_info['sha256']}
 report={'status':'complete' if len(rows)==24 and not failures else 'incomplete','loaded':len(rows),'record_bytes':496,'profiles':rows,'failures':failures,'lookup_keys':sorted(keys),'harness_history':history,'signature_settings':settings,
  'packet_sha256':hashlib.sha256(packets).hexdigest(),'original_code_sha256':oracle.hashes,'catalogue_sha256':sha(out/'cm-catalogue.json.gz'),
  'scope':'Original current fresh motor loader. Decoded DataBlock/name/format/TLS/allocator services supplied. No raw BLK parser certification. No factor tables in accepted packets. Compared raw flags 0/4/8/12; their game-mode labels are not guessed.',
  'sources':{str(p.relative_to(ROOT)):sha(p) for p in (Path(__file__),Path(__file__).with_name('motor_loader_oracle.py'))}}
 budget.json(out/'cm-motors.json',report);print(json.dumps({'status':report['status'],'loaded':len(rows),'packet_bytes':len(packets),'failures':failures}));return max(budget.finish(),report['status']!='complete')
if __name__=='__main__':raise SystemExit(main())
