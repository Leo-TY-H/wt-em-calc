import hashlib,json,os,random,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from aircraft_max_oracle import AircraftMaxOracle
from validate import wsl

from aircraft_validate import corpus

def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);tool=ref.parent/'tools';out=ROOT/'outputs/seeker-cm'
 _,Budget=references(ref);budget=Budget(out,'aircraft-maximum-validation');oracle=AircraftMaxOracle(ref,binary)
 fixtures=bytearray();answers=bytearray();n=0
 for k,f in enumerate(corpus()):
  if k>=1024:break
  answers.extend(oracle.evaluate_maximum(f));fixtures.extend(f);n+=1
  if n==64 and (len(fixtures)+len(answers))*64>25000000:raise ValueError('Pilot exceeds budget')
  if n%1024==0:print(json.dumps({'original_cases':n}),flush=True)
 for name,data in [('aircraft-max-fixtures.bin',fixtures),('aircraft-max-expected.bin',answers)]:budget.write(out/name,lambda f,d=data:f.write(d),kind='diagnostic')
 native_power_calls=oracle.native_power.calls if oracle.native_power else 0
 if oracle.native_power:oracle.native_power.close()
 src=ROOT/'fm-port/seeker-cm';flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno'];checks={}
 def run(label,args,env=None):
  r=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':r.returncode,'stdout':r.stdout[-4000:],'stderr':r.stderr[-4000:]};return r.returncode==0
 if run('native_build',['wsl.exe','--','g++',*flags,wsl(src/'tools/aircraft_max_driver.cpp'),'-o',wsl(out/'aircraft-max-native')]):run('native',['wsl.exe','--',wsl(out/'aircraft-max-native'),wsl(out/'aircraft-max-fixtures.bin'),wsl(out/'aircraft-max-expected.bin')])
 lib=tool/'emsdk/upstream/emscripten/cache/sysroot/lib/wasm32-emscripten'
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/aircraft_max_driver.cpp'),str(lib/'libc.a'),str(lib/'libcompiler_rt.a'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/'aircraft-max.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),'aircraft-max','880','8',str(tool/'live-browser/node_modules/playwright')],env)
 report={'cases':n,'checks':checks,'native_avx_power_calls':native_power_calls,'scope':'Current14411c0a0 maximum-signature non-propeller branches; original engine emission child; supplied loaded state. Directional setup invocation is separate, not used as the maximum result. Unit maximum wrapper remains separate.',
  'original_code_sha256':oracle.hashes,'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),
  'sources':{str(p.relative_to(ROOT)):sha(p) for p in (src/'aircraft_max_signature.h',src/'aircraft_signature.h',src/'engine_emission.h',src/'thermal.h',src/'tools/aircraft_max_driver.cpp',src/'tools/aircraft_max_oracle.py',Path(__file__))},
  'status':'pass' if len(checks)==4 and all(c['code']==0 for c in checks.values()) else 'fail'}
 budget.json(out/'aircraft-max-validation.json',report);print(json.dumps(report));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
