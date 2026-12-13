"""Current full engine observation selection using actual fleet and edge inputs."""
import hashlib,json,os,random,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from engine_observation_oracle import EngineObservationOracle
from validate import wsl
def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);out=ROOT/'outputs/seeker-cm';src=ROOT/'fm-port/seeker-cm';tool=ref.parent/'tools'
 _,Budget=references(ref);budget=Budget(out,'engine-observation-validation');oracle=EngineObservationOracle(ref,binary);rng=random.Random(0x261069140e5c900)
 fixtures=bytearray();answers=bytearray()
 def add(f):fixtures.extend(f);answers.extend(oracle.evaluate_observation(bytes(f)))
 def base(n):
  f=bytearray(352)
  for j in range(16):
   struct.pack_into('<f',f,j*4,rng.choice([-1e10,-1000.,-0.,0.,1.,50.,100.,500.,1000.,1e10]));f[64+j]=rng.randrange(3)
   struct.pack_into('<h',f,80+j*2,rng.choice([-32768,-1000,-1,0,1,1000,32767]));f[112+j]=rng.randrange(3)
  f[128:136]=bytes([n%3!=0,0 if n%3==1 else 2,n%2,1,1,(n//2)%2,1,0])
  struct.pack_into('<5I',f,136,n%17,n%5,(n//3)%5,4,(n//5)%5)
  f[156:220]=bytes(rng.randrange(256) for _ in range(64));f[220:300]=bytes([0x69])*80;return f
 for n in range(306):add(base(n))
 fleet=json.loads((out/'fm-input-audit.json').read_text())
 for index,row in enumerate(fleet['units']):
  if row['status']!='available':raise ValueError('FM source unavailable')
  engines=row['inputs']['engines']
  for mode in range(3):
   f=base(index*3+mode);f[128]=mode!=0;f[129]=0 if mode==1 else 2;struct.pack_into('<I',f,136,len(engines))
   for j,engine in enumerate(engines):struct.pack_into('<f',f,j*4,engine['omega']);f[64+j]=engine['afterburner']
   add(f)
 for name,data in [('engine-observation-fixtures.bin',fixtures),('engine-observation-expected.bin',answers)]:
  if not budget.write(out/name,lambda f,d=data:f.write(d),kind='diagnostic'):raise ValueError('Engine observation evidence missing')
 flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno'];checks={}
 def run(label,args,env=None):
  r=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':r.returncode,'stdout':r.stdout[-6000:],'stderr':r.stderr[-4000:]};return r.returncode==0
 if run('native_build',['wsl.exe','--exec','g++',*flags,wsl(src/'tools/engine_observation_driver.cpp'),'-o',wsl(out/'engine-observation-native')]):run('native',['wsl.exe','--exec',wsl(out/'engine-observation-native'),wsl(out/'engine-observation-fixtures.bin'),wsl(out/'engine-observation-expected.bin')])
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/engine_observation_driver.cpp'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/'engine-observation.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),'engine-observation','352','88',str(tool/'live-browser/node_modules/playwright')],env)
 report={'cases':len(fixtures)//352,'synthetic_cases':306,'fleet_aircraft':len(fleet['units']),'fleet_cases':len(fleet['units'])*3,'checks':checks,'pilot_bytes':440,'corpus_bytes':len(fixtures)+len(answers),
  'scope':'Complete current observation selector including registry/cache selection, quantization and unchanged output tail. Only mutex side effects supplied. Fleet raw engine values are actual initial snapshots; synchronized/cache fields are explicit numerical fixtures. Live world-mode and producer binding remains separate.',
  'resolved_harness_failures':[{'case':0,'cause':'Unicorn mem_write requires immutable bytes; the initial harness passed bytearray slices before executing original code.','fix':'Convert fixture transport to bytes at the oracle boundary; no game data or instructions changed.'}],
  'original_code_sha256':oracle.hashes,'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),'fleet_input_sha256':sha(out/'fm-input-audit.json'),
  'sources':{str(p.relative_to(ROOT)):sha(p) for p in (src/'engine_observation.h',src/'tools/engine_observation_driver.cpp',src/'tools/engine_observation_oracle.py',Path(__file__))},
  'status':'pass' if len(checks)==4 and all(v['code']==0 for v in checks.values()) else 'fail'}
 budget.json(out/'engine-observation-validation.json',report);print(json.dumps({'status':report['status'],'cases':report['cases'],'checks':{k:{'code':v['code'],'stdout':v['stdout'],'stderr':v['stderr']} for k,v in checks.items()}}));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
