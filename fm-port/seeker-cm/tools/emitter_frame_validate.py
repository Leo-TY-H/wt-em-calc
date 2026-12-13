"""Native mount-frame normalization and missing-name fallback, absent parentNode."""
import gzip,hashlib,json,os,random,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from emitter_frame_oracle import EmitterFrameOracle
from validate import wsl

def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);out=ROOT/'outputs/seeker-cm';src=ROOT/'fm-port/seeker-cm';tool=ref.parent/'tools'
 _,Budget=references(ref);budget=Budget(out,'emitter-frame-validation');oracle=EmitterFrameOracle(ref,binary)
 poses=json.loads(gzip.decompress((out/'cm-emitter-poses.json.gz').read_bytes()));catalogue=json.loads(gzip.decompress((out/'cm-catalogue.json.gz').read_bytes()));real=json.loads((out/'cm-emitter-real-nodes-audit.json').read_text())
 if real['count']:raise ValueError('Actual emitter_real nodes require retained inputs before frame generation')
 for unit in catalogue['aircraft']:
  for mount in unit['mounts']:
   if any(k in mount['entry'] for k in ('parentNode','emitterOffset','turret','invertedAxisEmitter','skipAxisEmitterCheck','useEmitter')):raise ValueError('Additional current CM mount frame path requires implementation')
 fixtures=bytearray();answers=bytearray();models={};fallbacks=[];rng=random.Random(0x26106914b0216)
 def add(f):
  result=oracle.evaluate_frame(f);fixtures.extend(f);answers.extend(result);return result
 for n in range(64):
  values=[rng.uniform(-2,2) for _ in range(16)] if n%11 else [0.]*16
  f=struct.pack('<19fI',*values,*((0.,-0.,0.) if n%3 else (.25,-.5,1.)),int(n%7!=0));add(f)
 for model,row in sorted(poses['models'].items()):
  frames={}
  for emitter,bits in sorted(row['emitter_world_matrix_bits'].items()):
   f=struct.pack('<16I3fI',*bits,0.,0.,0.,1);result=add(f)
   frames[emitter]={'frame_bits':list(struct.unpack('<12I',result)),'lookup':'native_node_found'}
  for missing in row['missing_emitters']:
   f=bytes(76)+struct.pack('<I',0);result=add(f);emitter=missing['emitter']
   frames[emitter]={'frame_bits':list(struct.unpack('<12I',result)),'lookup':'native_missing_name_identity_branch'}
   fallbacks.append({'model':model,'emitter':emitter})
  models[model]={'source_stream_sha256':row['source_stream_sha256'],'emitters':frames}
 for name,data in [('emitter-frame-fixtures.bin',fixtures),('emitter-frame-expected.bin',answers)]:
  if not budget.write(out/name,lambda f,d=data:f.write(d),kind='diagnostic'):raise ValueError('Emitter frame evidence missing')
 budget.json(out/'cm-loaded-emitter-frames.json.gz',{'status':'native_mount_frame_output','models':models,'fallbacks':fallbacks,'scope':'Current mount-loader frame with no parentNode/offset/turret overrides. Missing names are confirmed against available installed resources, not missing input files. Firing/creation binding remains separate.'},kind='diagnostic')
 flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno'];checks={}
 def run(label,args,env=None):
  r=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':r.returncode,'stdout':r.stdout[-4000:],'stderr':r.stderr[-4000:]};return r.returncode==0
 if run('native_build',['wsl.exe','--exec','g++',*flags,wsl(src/'tools/emitter_frame_driver.cpp'),'-o',wsl(out/'emitter-frame-native')]):run('native',['wsl.exe','--exec',wsl(out/'emitter-frame-native'),wsl(out/'emitter-frame-fixtures.bin'),wsl(out/'emitter-frame-expected.bin')])
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/emitter_frame_driver.cpp'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/'emitter-frame.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),'emitter-frame','80','48',str(tool/'live-browser/node_modules/playwright')],env)
 report={'cases':len(fixtures)//80,'synthetic_cases':64,'models':len(models),'loaded_frames':sum(len(r['emitters']) for r in models.values()),'fallbacks':fallbacks,'checks':checks,'scope':'Current weapon mount normalization and confirmed missing-name identity branch; absent parentNode. No generic fallback for missing source resources and no complete launch binding claim.',
  'original_code_sha256':oracle.hashes,'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),'poses_sha256':sha(out/'cm-emitter-poses.json.gz'),'frames_sha256':sha(out/'cm-loaded-emitter-frames.json.gz'),
  'sources':{str(p.relative_to(ROOT)):sha(p) for p in (src/'emitter_frame.h',src/'tools/emitter_frame_driver.cpp',src/'tools/emitter_frame_oracle.py',Path(__file__))},
  'status':'pass' if len(checks)==4 and all(v['code']==0 for v in checks.values()) else 'fail'}
 budget.json(out/'emitter-frame-validation.json',report);print(json.dumps({'status':report['status'],'cases':report['cases'],'frames':report['loaded_frames'],'fallbacks':fallbacks,'checks':{k:{'code':v['code'],'stdout':v['stdout'],'stderr':v['stderr']} for k,v in checks.items()}}));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
