import hashlib,json,os,random,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from filter_oracle import FilterOracle
from validate import wsl

def corpus():
 rng=random.Random(0x2610711434)
 for n in range(8192):
  props=[(.2,.7,1.2)[n%3],.5,.1,0.,0.,(.0,.3,2.)[(n//3)%3],.85,.2,(0.,.01,1.,20.)[(n//9)%4]]
  state=[rng.uniform(-.9,.9) for _ in range(2)]+[rng.uniform(-1,1) for _ in range(3)]+[rng.uniform(-5,5) for _ in range(3)]
  if n%13==0:state[2:5]=[0.,0.,0.]
  if n%17==0:state[5:]=[0.,0.,0.]
  q=((0.,0.,0.,1.),(.1,.2,.3,.9),(0.,0.,0.,0.),(0.,.6,0.,.8))[(n//36)%4]
  measurement=[rng.uniform(-1,1) for _ in range(3)]
  if n%19==0:measurement=[-0.,0.,-0.]
  if n%23==0:measurement=[1.,1e-10,-1e-20]
  dt=(1./48.,.00001,.125)[(n//144)%3]
  yield struct.pack('<25f3I',*props,*state,*q,*measurement,dt,(n//432)%2,(n//864)%2,(n//1728)%2)

def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);tool=ref.parent/'tools';out=ROOT/'outputs/seeker-cm'
 _,Budget=references(ref);budget=Budget(out,'shared-filter-validation');oracle=FilterOracle(ref,binary)
 fixtures=bytearray();answers=bytearray();n=0;coasts=0
 for f in corpus():
  result=oracle.evaluate_filter(f);fixtures.extend(f);answers.extend(result);n+=1;coasts+=bool(struct.unpack_from('<I',f,108)[0])
  if n==64 and (len(fixtures)+len(answers))*128>25000000:raise ValueError('Pilot exceeds budget')
 for name,data in [('filter-fixtures.bin',fixtures),('filter-expected.bin',answers)]:budget.write(out/name,lambda f,d=data:f.write(d),kind='diagnostic')
 src=ROOT/'fm-port/seeker-cm';flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno'];checks={}
 def run(label,args,env=None):
  r=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':r.returncode,'stdout':r.stdout[-4000:],'stderr':r.stderr[-4000:]};return r.returncode==0
 if run('native_build',['wsl.exe','--','g++',*flags,wsl(src/'tools/filter_driver.cpp'),'-o',wsl(out/'filter-native')]):run('native',['wsl.exe','--',wsl(out/'filter-native'),wsl(out/'filter-fixtures.bin'),wsl(out/'filter-expected.bin')])
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/filter_driver.cpp'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/'filter.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),'filter','112','32',str(tool/'live-browser/node_modules/playwright')],env)
 report={'cases':n,'coast_cases':coasts,'measurement_cases':n-coasts,'checks':checks,
  'scope':'Current measurement/coast state transitions with original atan2f; finite inputs, positive dt, supplied properties; FP diagnostic status services excluded',
  'original_code_sha256':oracle.hashes,'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),
  'sources':{str(p.relative_to(ROOT)):sha(p) for p in (src/'seeker_filter.h',src/'atan_table.h',src/'tools/filter_driver.cpp',src/'tools/filter_oracle.py',src/'tools/finite_oracle.py',Path(__file__))},
  'status':'pass' if len(checks)==4 and all(c['code']==0 for c in checks.values()) else 'fail'}
 budget.json(out/'filter-validation.json',report);print(json.dumps(report));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
