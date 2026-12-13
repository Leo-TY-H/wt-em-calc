import hashlib,json,os,random,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from frame_oracle import FrameOracle
from validate import wsl

def corpus():
 rng=random.Random(0x2610711430)
 for n in range(8192):
  q=((0.,0.,0.,1.),(.1,.2,.3,.9),(0.,0.,0.,0.),(0.,.6,0.,.8),(0.,0.,.70710677,.70710677))[n%5]
  angles=[rng.uniform(-3.14159,3.14159),rng.uniform(-1.57,1.57)]
  if n%13==0:angles=[0.,0.]
  if n%17==0:angles=[-0.,0.]
  if n%19==0:angles=[3.141592653589793,-1.5707963267948966]
  yield struct.pack('<9f',*q,*angles,20.,2000.,-30.)

def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);tool=ref.parent/'tools';out=ROOT/'outputs/seeker-cm'
 _,Budget=references(ref);budget=Budget(out,'optical-frame-validation');oracle=FrameOracle(ref,binary)
 fixtures=bytearray();answers=bytearray();n=0
 for f in corpus():
  answers.extend(oracle.evaluate_frame(f));fixtures.extend(f);n+=1
  if n==64 and (len(fixtures)+len(answers))*128>25000000:raise ValueError('Pilot exceeds budget')
 for name,data in [('frame-fixtures.bin',fixtures),('frame-expected.bin',answers)]:budget.write(out/name,lambda f,d=data:f.write(d),kind='diagnostic')
 src=ROOT/'fm-port/seeker-cm';flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno'];checks={}
 def run(label,args,env=None):
  r=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':r.returncode,'stdout':r.stdout[-4000:],'stderr':r.stderr[-4000:]};return r.returncode==0
 if run('native_build',['wsl.exe','--','g++',*flags,wsl(src/'tools/frame_driver.cpp'),'-o',wsl(out/'frame-native')]):run('native',['wsl.exe','--',wsl(out/'frame-native'),wsl(out/'frame-fixtures.bin'),wsl(out/'frame-expected.bin')])
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/frame_driver.cpp'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/'frame.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),'frame','36','48',str(tool/'live-browser/node_modules/playwright')],env)
 report={'cases':n,'checks':checks,'scope':'Whole current boresight plus exact observation-frame prefix, supplied body quaternion/angles/position; finite regulated angle domain',
  'original_code_sha256':oracle.hashes,'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),
  'sources':{str(p.relative_to(ROOT)):sha(p) for p in (src/'optical_frame.h',src/'seeker_filter.h',src/'tools/frame_driver.cpp',src/'tools/frame_oracle.py',Path(__file__))},
  'status':'pass' if len(checks)==4 and all(c['code']==0 for c in checks.values()) else 'fail'}
 budget.json(out/'frame-validation.json',report);print(json.dumps(report));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
