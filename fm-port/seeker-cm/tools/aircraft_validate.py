import hashlib,json,os,random,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from aircraft_oracle import AircraftOracle
from validate import wsl

def corpus():
 rng=random.Random(0x261069411c5e0)
 for n in range(4096):
  f=bytearray(880);family=(4,4,4,1,3,6,2,7)[n%8]
  mask=(0,1,2,128,1024,131,1155,0xffffffff,32768,65536)[(n//8)%10]
  struct.pack_into('<2If',f,0,family,mask,(0.,.5,1.,2.)[(n//80)%4]);struct.pack_into('<6f',f,12,-6.,-2.,-3.,8.,3.,4.)
  struct.pack_into('<12f',f,36,.17,.03,.9,2.1,.6,.8,1.,.4,1.2,.7,.2,1.5)
  struct.pack_into('<3f',f,84,(-1.2,-1.,-.3,0.,.7,1.,1.2)[(n//320)%7],.1,-.2)
  struct.pack_into('<3f',f,96,0.,1.,0.);struct.pack_into('<3f',f,108,3.,4.,2.)
  struct.pack_into('<5f',f,120,(-1.,1.)[(n//2)%2],0.,0.,(-1.,-.5,0.,.5,1.)[(n//4)%5],(0.,1.,10.,100.)[(n//20)%4])
  struct.pack_into('<2f',f,140,13.7,8.9);struct.pack_into('<2d3f3I',f,152,(-50.,0.,4000.,18300.,24000.)[(n//3)%5],123.4,(0.,.9,2.)[(n//15)%3],18300.,1.225,(n//45)%5,0,0)
  struct.pack_into('<8I',f,192,1,2,1,128,1024,32768,65536,0x10000)
  struct.pack_into('<12f2I',f,224,.001,1.2,1.7,.42,1.,4.5,2.3,.7,.01,288.16,.003,10.,(n//225)%5,(n//5)%2)
  for j in range(4):struct.pack_into('<3f',f,280+j*12,j*6000.,1./6000.,.3+j*.2)
  for i in range(4):
   a=328+i*136
   struct.pack_into('<I5f2If3I',f,a,(0,1,2,3,5,6)[(n//6+i)%6],1234.7,567.3,987.6,.0011,1.3,(0,3,4)[(n//18+i)%3],(0,1,2)[(n//54+i)%3],(0.,250.,1024.,1536.)[(n//162+i)%4],(n+i)%2,(n//2+i)%3,(n//6+i)%4)
   struct.pack_into('<6f',f,a+48,-3.+i,.2*i,i*.6,1.,0.,0.)
   for j in range(9):struct.pack_into('<f',f,a+72+j*4,rng.uniform(-3.,3.))
   struct.pack_into('<6f',f,a+108,123.7,1.9,456.8,.3,2.3,1024.)
  yield bytes(f)

def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);tool=ref.parent/'tools';out=ROOT/'outputs/seeker-cm'
 _,Budget=references(ref);budget=Budget(out,'aircraft-signature-validation');oracle=AircraftOracle(ref,binary)
 fixtures=bytearray();answers=bytearray();n=0
 for f in corpus():
  answers.extend(oracle.evaluate_aircraft(f));fixtures.extend(f);n+=1
  if n==64 and (len(fixtures)+len(answers))*64>25000000:raise ValueError('Pilot exceeds budget')
  if n%1024==0:print(json.dumps({'original_cases':n}),flush=True)
 for name,data in [('aircraft-fixtures.bin',fixtures),('aircraft-expected.bin',answers)]:budget.write(out/name,lambda f,d=data:f.write(d),kind='diagnostic')
 native_power_calls=oracle.native_power.calls if oracle.native_power else 0
 if oracle.native_power:oracle.native_power.close()
 src=ROOT/'fm-port/seeker-cm';flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno'];checks={}
 def run(label,args,env=None):
  r=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':r.returncode,'stdout':r.stdout[-4000:],'stderr':r.stderr[-4000:]};return r.returncode==0
 if run('native_build',['wsl.exe','--','g++',*flags,wsl(src/'tools/aircraft_driver.cpp'),'-o',wsl(out/'aircraft-native')]):run('native',['wsl.exe','--',wsl(out/'aircraft-native'),wsl(out/'aircraft-fixtures.bin'),wsl(out/'aircraft-expected.bin')])
 lib=tool/'emsdk/upstream/emscripten/cache/sysroot/lib/wasm32-emscripten'
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/aircraft_driver.cpp'),str(lib/'libc.a'),str(lib/'libcompiler_rt.a'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/'aircraft.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),'aircraft','880','64',str(tool/'live-browser/node_modules/playwright')],env)
 report={'cases':n,'checks':checks,'native_avx_power_calls':native_power_calls,'scope':'Current aircraft FM signature non-propeller branches; original engine emission child; IR source admission and centroid, body thermal and radar aspect; supplied query/loaded state, no unit-wrapper additions',
  'original_code_sha256':oracle.hashes,'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),
  'sources':{str(p.relative_to(ROOT)):sha(p) for p in (src/'aircraft_signature.h',src/'engine_emission.h',src/'thermal.h',src/'tools/aircraft_driver.cpp',src/'tools/aircraft_oracle.py',Path(__file__))},
  'status':'pass' if len(checks)==4 and all(c['code']==0 for c in checks.values()) else 'fail'}
 budget.json(out/'aircraft-validation.json',report);print(json.dumps(report));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
