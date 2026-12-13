"""Connected current aircraft observation/core/unit-wrapper comparison."""
import hashlib,json,os,random,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from aircraft_source_oracle import AircraftSourceOracle
from aircraft_validate import corpus
from validate import wsl
def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);out=ROOT/'outputs/seeker-cm';src=ROOT/'fm-port/seeker-cm';tool=ref.parent/'tools';_,Budget=references(ref);budget=Budget(out,'aircraft-source-validation');oracle=AircraftSourceOracle(ref,binary)
 fixtures=bytearray();answers=bytearray();rng=random.Random(0x261069140e5ce70);base=list(corpus())
 try:
  for n in range(512):
   f=bytearray(1360);f[:880]=base[(n*7)%len(base)]
   struct.pack_into('<2f3I2H4BfIi',f,880,(.5,1.,1.5)[n%3],(.5,1.,2.)[(n//3)%3],rng.getrandbits(32),n%3,(0,0x4,0x1000014)[(n//9)%3],(n//27)%3,(0,13)[(n//81)%2],n%2,(n//2)%3,(n//6)%2,0,(-.5,0.,.1,.5,1.,1.5)[(n//12)%6],n%5,(n//5)%17)
   struct.pack_into('<6f',f,920,.5,3.,4.,.2,1.,.4);struct.pack_into('<6f',f,944,-5.,-1.,-3.,7.,4.,2.);struct.pack_into('<If',f,968,n%17,1.2345)
   for j in range(4):struct.pack_into('<4Bf8x',f,976+16*j,(n+j)%3!=0,(n+j)%3,(n//3+j)%2,0,rng.choice([0.,.2,1.,3.]))
   for j in range(16):struct.pack_into('<f',f,1040+4*j,0. if n%11==0 else rng.uniform(.25,8.));struct.pack_into('<f',f,1104+4*j,rng.uniform(.5,16.))
   for j in range(3):
    signal=(0.,.25,1.,10.,100.)[(n+j)%5];values=[signal]+[rng.uniform(-2,2)*signal for _ in range(12)]
    struct.pack_into('<13f2I',f,1168+j*60,*values,rng.getrandbits(32),rng.getrandbits(32))
   raw=bytes(f);answer=oracle.evaluate_source(raw);fixtures.extend(raw);answers.extend(answer)
 finally:
  if oracle.native_power:oracle.native_power.close()
 for name,data in [('aircraft-source-fixtures.bin',fixtures),('aircraft-source-expected.bin',answers)]:
  if not budget.write(out/name,lambda f,d=data:f.write(d),kind='diagnostic'):raise ValueError('Aircraft source evidence missing')
 flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno'];checks={}
 def run(label,args,env=None):
  r=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':r.returncode,'stdout':r.stdout[-6000:],'stderr':r.stderr[-4000:]};return r.returncode==0
 if run('native_build',['wsl.exe','--exec','g++',*flags,wsl(src/'tools/aircraft_source_driver.cpp'),'-o',wsl(out/'aircraft-source-native')]):run('native',['wsl.exe','--exec',wsl(out/'aircraft-source-native'),wsl(out/'aircraft-source-fixtures.bin'),wsl(out/'aircraft-source-expected.bin')])
 lib=tool/'emsdk/upstream/emscripten/cache/sysroot/lib/wasm32-emscripten'
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/aircraft_source_driver.cpp'),str(lib/'libc.a'),str(lib/'libcompiler_rt.a'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/'aircraft-source.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),'aircraft-source','1360','96',str(tool/'live-browser/node_modules/playwright')],env)
 report={'status':'pass' if len(checks)==4 and all(v['code']==0 for v in checks.values()) else 'fail','cases':512,'checks':checks,'pilot_bytes':1456,'corpus_bytes':len(fixtures)+len(answers),'original_code_sha256':oracle.hashes,'original_zero_power_calls':oracle.zero_power_calls,
  'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),'scope':'Actual current observation selector (raw branch), aircraft core/engine and full unit numerical wrapper. Current Gun external/RCS leaf instructions execute. Bounds and three auxiliary signature records supplied. Includes projected[4] write footprint and callback arguments/order; static asset/live source binding remains separate.',
  'sources':{str(p.relative_to(ROOT)):sha(p) for p in (src/'aircraft_source.h',src/'aircraft_signature.h',src/'engine_emission.h',src/'thermal.h',src/'tools/aircraft_source_driver.cpp',src/'tools/aircraft_source_oracle.py',Path(__file__))}}
 budget.json(out/'aircraft-source-validation.json',report);print(json.dumps({'status':report['status'],'cases':512,'checks':{k:{'code':v['code'],'stdout':v['stdout'],'stderr':v['stderr']} for k,v in checks.items()}}));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
