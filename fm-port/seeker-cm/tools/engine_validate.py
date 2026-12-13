import hashlib,json,os,random,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from engine_oracle import EngineOracle
from validate import wsl

def corpus():
 rng=random.Random(0x261069165180)
 for n in range(8192):
  f=bytearray(560)
  struct.pack_into('<I5f2If2I',f,0,(0,1,2,3,4,5,6,7)[n%8],1234.7,567.3,987.6,.0011,1.3,(0,3,4)[(n//8)%3],(0,1,2)[(n//24)%3],(0.,250.,1024.,1536.)[(n//72)%4],(n//2)%2,(0,1,2)[(n//3)%3])
  struct.pack_into('<2d3f',f,48,(-100.,0.,4000.25,18300.,23000.)[(n//5)%5],(-20.,0.,150.25,350.,700.)[(n//25)%5],.9,18300.,1.225)
  struct.pack_into('<6f',f,76,123.7,1.9,456.8,.3,2.3,(0.,4.e-19,1024.)[(n//125)%3])
  ni,nj=((1,1),(1,4),(4,1),(4,4))[n%4];nc=ni*nj if (n//4)%4 else 0
  struct.pack_into('<5I',f,100,ni,nj,nc,(n//6)%2,(n//12)%5)
  struct.pack_into('<8f',f,120,1.3,1.,.5,.1,0.,100.,300.,600.)
  for j in range(64):struct.pack_into('<f',f,152+j*4,rng.uniform(.1,2.))
  for j in range(4):struct.pack_into('<ffI',f,408+12*j,j*.5,2.,(j+2)%4)
  for j in range(20):struct.pack_into('<f',f,456+j*4,rng.uniform(-.5,2.))
  struct.pack_into('<4f2I',f,536,(-.2,.1,.5,.8,1.,1.3,1.5)[(n//60)%7],(-10.,0.,100.,250.,300.,600.,700.)[(n//420)%7],(-256.,0.,512.,1024.,2048.)[(n//7)%5],(-.25,0.,.25,1.,1.25)[(n//35)%5],(n//17)%max(ni-1,1),(n//19)%max(nj-1,1))
  # The original multi-cell one-column leaf reads the next column past the last
  # logical cell. Keep the allocated native padding: 16 stored cells always.
  yield bytes(f)

def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);tool=ref.parent/'tools';out=ROOT/'outputs/seeker-cm'
 _,Budget=references(ref);budget=Budget(out,'engine-emission-validation');oracle=EngineOracle(ref,binary)
 fixtures=bytearray();answers=bytearray();n=0
 for f in corpus():
  answers.extend(oracle.evaluate_engine(f));fixtures.extend(f);n+=1
  if n==64 and (len(fixtures)+len(answers))*128>25000000:raise ValueError('Pilot exceeds budget')
  if n%1024==0:print(json.dumps({'original_cases':n}),flush=True)
 for name,data in [('engine-fixtures.bin',fixtures),('engine-expected.bin',answers)]:budget.write(out/name,lambda f,d=data:f.write(d),kind='diagnostic')
 src=ROOT/'fm-port/seeker-cm';flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno'];checks={}
 def run(label,args,env=None):
  r=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':r.returncode,'stdout':r.stdout[-4000:],'stderr':r.stderr[-4000:]};return r.returncode==0
 if run('native_build',['wsl.exe','--','g++',*flags,wsl(src/'tools/engine_driver.cpp'),'-o',wsl(out/'engine-native')]):run('native',['wsl.exe','--',wsl(out/'engine-native'),wsl(out/'engine-fixtures.bin'),wsl(out/'engine-expected.bin')])
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/engine_driver.cpp'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/'engine.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),'engine','560','48',str(tool/'live-browser/node_modules/playwright')],env)
 report={'cases':n,'checks':checks,'scope':'Complete current engine output, turbine lookup and table numerical functions; loaded inputs; no substituted math or native services; table padding preserved; finite inputs and valid grid indices',
  'original_code_sha256':oracle.hashes,'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),
  'sources':{str(p.relative_to(ROOT)):sha(p) for p in (src/'engine_emission.h',src/'tools/engine_driver.cpp',src/'tools/engine_oracle.py',Path(__file__))},
  'status':'pass' if len(checks)==4 and all(c['code']==0 for c in checks.values()) else 'fail'}
 budget.json(out/'engine-validation.json',report);print(json.dumps(report));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
