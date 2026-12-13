"""Current common/rocket launch records with resolved attachment and motion."""
import gzip,hashlib,json,os,random,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from launch_record_oracle import LaunchRecordOracle
from validate import wsl

IDENTITY=(1.,0.,0.,0.,1.,0.,0.,0.,1.,0.,0.,0.)
def make_case(n,attachment,synthetic):
 f=bytearray(488);struct.pack_into('<I',f,0,(0,1234567,0xffffffff,0x80000001)[n%4]);f[4:12]=bytes((n%4,n%2,(n%3)*16+n%16,(n//2)%2,n%2,n%4 if synthetic else 3,int(n%5!=0) if synthetic else 1,int(n%3!=0)))
 struct.pack_into('<6I',f,12,14,n,0xfffffffe,(0x80000000 if n%2 else 0)|(n%127),(-1,0,1,15,32767)[n%5]&0xffffffff,(0,1,90,180)[n%4])
 owner=list(((1.,0.,0.,0.,1.,0.,0.,0.,1.),(0.,0.,-1.,0.,1.,0.,1.,0.,0.),(0.,1.,0.,-1.,0.,0.,0.,0.,1.))[n%3])+[1000.,2000.,-3000.]
 rate=(0.,0.,0.) if n%4==0 else (.125,-.25,.375)
 mount=IDENTITY[:9] if n%2 else (0.,1.,0.,-1.,0.,0.,0.,0.,1.)
 extra=(.5,-1.,2.) if n%3==0 else (0.,0.,0.)
 floats=(*owner,*attachment,*rate,250.,10.,-30.,0.,0.,0.,*mount,*extra,249.,11.,-29.,float(n)/48,.125,.75)
 if len(floats)!=51:raise ValueError('Launch record input layout')
 struct.pack_into('<51f',f,36,*floats);f[240:]=bytes([0xa5 if n%2 else 0x69])*248;struct.pack_into('<Q',f,240+0x90,0x22001a000);return bytes(f)

def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);out=ROOT/'outputs/seeker-cm';src=ROOT/'fm-port/seeker-cm';tool=ref.parent/'tools'
 _,Budget=references(ref);budget=Budget(out,'cm-launch-record-validation');oracle=LaunchRecordOracle(ref,binary)
 fixtures=bytearray();answers=bytearray();rng=random.Random(0x26106914361b0);n=0
 for k in range(128):
  attachment=list(IDENTITY)
  if k%5:
   for i in range(9):attachment[i]=rng.uniform(-1.2,1.2)
  attachment[9:12]=[rng.uniform(-5.,5.) for _ in range(3)]
  f=make_case(k,attachment,True);answers.extend(oracle.evaluate_record(f));fixtures.extend(f);n+=1
 frames=json.loads(gzip.decompress((out/'cm-loaded-emitter-frames.json.gz').read_bytes()));case_sources=[]
 for model,row in sorted(frames['models'].items()):
  for name,record in sorted(row['emitters'].items()):
   attachment=struct.unpack('<12f',struct.pack('<12I',*record['frame_bits']));f=make_case(n,attachment,False)
   answers.extend(oracle.evaluate_record(f));fixtures.extend(f);case_sources.append({'case':n,'model':model,'emitter':name});n+=1
 if len(fixtures)+len(answers)>1000000:raise ValueError('Launch corpus retention ceiling')
 for name,data in [('launch-record-fixtures.bin',fixtures),('launch-record-expected.bin',answers)]:
  if not budget.write(out/name,lambda f,d=data:f.write(d),kind='diagnostic'):raise ValueError('Launch record evidence missing')
 flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno'];checks={}
 def run(label,args,env=None):
  r=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':r.returncode,'stdout':r.stdout[-4000:],'stderr':r.stderr[-4000:]};return r.returncode==0
 if run('native_build',['wsl.exe','--exec','g++',*flags,wsl(src/'tools/launch_record_driver.cpp'),'-o',wsl(out/'launch-record-native')]):run('native',['wsl.exe','--exec',wsl(out/'launch-record-native'),wsl(out/'launch-record-fixtures.bin'),wsl(out/'launch-record-expected.bin')])
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/launch_record_driver.cpp'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/'launch-record.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),'launch-record','488','252',str(tool/'live-browser/node_modules/playwright')],env)
 report={'cases':n,'synthetic_cases':128,'current_emitter_cases':len(case_sources),'case_sources':case_sources,'checks':checks,
  'scope':'Current dispatcher defined initialization, common numeric launch record and rocket wrapper; complete record bytes/padding and global seed. Resolved attachment, selected motion and registry inputs; original capacity/zero-extra-rate methods. Auxiliary serialization absent; upstream attachment/motion services and downstream factory separate.',
  'original_code_sha256':oracle.hashes,'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),'emitter_frames_sha256':sha(out/'cm-loaded-emitter-frames.json.gz'),
  'sources':{str(p.relative_to(ROOT)):sha(p) for p in (src/'launch_record.h',src/'weapon_random.h',src/'tools/launch_record_driver.cpp',src/'tools/launch_record_oracle.py',Path(__file__))},
  'status':'pass' if len(checks)==4 and all(v['code']==0 for v in checks.values()) else 'fail'}
 budget.json(out/'launch-record-validation.json',report);print(json.dumps({'status':report['status'],'cases':n,'checks':{k:{'code':v['code'],'stdout':v['stdout'],'stderr':v['stderr']} for k,v in checks.items()}}));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
