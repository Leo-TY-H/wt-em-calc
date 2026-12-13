import hashlib,json,os,random,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from cloud_oracle import CloudOracle
from validate import wsl

def corpus():
 rng=random.Random(0x26106914273b6);threshold=struct.unpack('<I',struct.pack('<f',1.e-9))[0];adjacent=[struct.unpack('<f',struct.pack('<I',threshold+k))[0] for k in (-1,0,1)]
 for n in range(8192):
  old=(-0.,0.,1.,35.,80.,100.)[(n//3)%6];height=(-100.,0.,1000.,18300.,30000.,1.e6)[(n//18)%6]
  velocity=[rng.uniform(-500.,500.) for _ in range(3)] if n%4 else [0.,0.,0.]
  dt=(0.,1./48.,.01,.1,1.)[(n//108)%5];speed=(0.,.05,100.)[(n//540)%3];viscosity=(0.,1.)[(n//1620)%2]
  tau=(0.,.02,.3,*adjacent)[(n//3240)%6];maximum=(75.,80.)[(n//7)%2];mult=(.1,1.,2.)[(n//14)%3]
  if n>=7000:height=0.;density=1.;tau=adjacent[n%3]
  else:density=(.4,1.225)[(n//42)%2]
  yield struct.pack('<13f2I',old,height,*velocity,dt,speed,viscosity,tau,maximum,mult,18300.,density,(0,1,1,2)[n%4],(n//4)%2)

def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);tool=ref.parent/'tools';out=ROOT/'outputs/seeker-cm';_,Budget=references(ref);budget=Budget(out,'cloud-radius-validation');oracle=CloudOracle(ref,binary)
 fixtures=bytearray();answers=bytearray();n=0
 for f in corpus():
  answers.extend(oracle.evaluate_cloud(f));fixtures.extend(f);n+=1
  if n==64 and (len(fixtures)+len(answers))*128>25000000:raise ValueError('Pilot exceeds budget')
 for name,data in [('cloud-fixtures.bin',fixtures),('cloud-expected.bin',answers)]:budget.write(out/name,lambda f,d=data:f.write(d),kind='diagnostic')
 avx_calls=oracle.native_math.exp_calls if oracle.native_math else 0
 if oracle.native_math:oracle.native_math.close()
 src=ROOT/'fm-port/seeker-cm';flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno'];checks={}
 def run(label,args,env=None):
  r=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':r.returncode,'stdout':r.stdout[-4000:],'stderr':r.stderr[-4000:]};return r.returncode==0
 if run('native_build',['wsl.exe','--exec','g++',*flags,wsl(src/'tools/cloud_driver.cpp'),'-o',wsl(out/'cloud-native')]):run('native',['wsl.exe','--exec',wsl(out/'cloud-native'),wsl(out/'cloud-fixtures.bin'),wsl(out/'cloud-expected.bin')])
 lib=tool/'emsdk/upstream/emscripten/cache/sysroot/lib/wasm32-emscripten'
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/cloud_driver.cpp'),str(lib/'libc.a'),str(lib/'libcompiler_rt.a'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/'cloud.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),'cloud','60','4',str(tool/'live-browser/node_modules/playwright')],env)
 report={'cases':n,'checks':checks,'native_avx_exp_calls':avx_calls,'diagnostic_services':oracle.reports,'floating_status_services':oracle.flags,'scope':'Complete current radius-update slice and original exp numeric path; explicit atmosphere/cloud settings and current projectile state. Motion, caller admission, lifetime and removal excluded.',
  'original_code_sha256':oracle.hashes,'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),
  'sources':{str(p.relative_to(ROOT)):sha(p) for p in (src/'cloud_radius.h',src/'response_math.h',src/'tools/cloud_driver.cpp',src/'tools/cloud_oracle.py',src/'tools/native_power_windows.py',Path(__file__))},
  'status':'pass' if len(checks)==4 and all(c['code']==0 for c in checks.values()) else 'fail'}
 budget.json(out/'cloud-validation.json',report);print(json.dumps(report));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
