import hashlib,json,os,random,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from radar_frame_oracle import RadarFrameOracle
from validate import wsl

def corpus():
 rng=random.Random(0x261069413b820)
 for n in range(8192):
  f=bytearray(656)
  for off in (0,0x50):struct.pack_into('<13f',f,off,.9,20.,.01,1.,.4,2.,.95,10.,.02,1.,.3,3.,1.)
  struct.pack_into('<2f',f,0x34,(1.e10,1.)[(n//2)%2],1.7);f[0x3c]=(n//4)%3;struct.pack_into('<f',f,0x84,1.e4)
  f[0x110]=(n//12)%2;struct.pack_into('<4f',f,0x114,100.,1000.,.5,.0001);struct.pack_into('<I',f,0x124,(1,2,3,4)[(n//24)%4]);f[0x130]=(n//96)%2
  struct.pack_into('<4f',f,0x13c,*((0.,.5,60.,0.),(60.,.25,10.,1.))[(n//192)%2])
  q=336;identity=(1.,0.,0.,0.,1.,0.,0.,0.,1.);reverse=(-1.,0.,0.,0.,1.,0.,0.,0.,-1.)
  transmitter=(0.,1000.,0.);receiver=((0.,1000.,0.),(1.,1000.,0.),(500.,1000.,-20.),(0.,1200.,0.))[(n//384)%4]
  struct.pack_into('<12f',f,q,*identity,*transmitter);struct.pack_into('<3f',f,q+0x30,220.,5.,-10.);struct.pack_into('<12f',f,q+0x40,*(reverse if n%17==0 else identity),*receiver);struct.pack_into('<3f',f,q+0x70,200.,10.,30.)
  target=((-100.,5.,100.,1000.,10000.,200000.)[(n//1536)%6],(0.,10.,50.,1000.,10000.)[(n//5)%5],rng.uniform(-30.,30.))
  struct.pack_into('<3f',f,q+0x88,*target);quat=((0.,0.,0.,1.),(.1,.2,.3,.9),(0.,0.,0.,0.))[(n//768)%3];struct.pack_into('<4f',f,q+0x94,*quat)
  struct.pack_into('<3f',f,q+0xa4,.2,-.1,.3);struct.pack_into('<3f',f,q+0xb0,*((0.,0.,0.),(4.,3.,2.),(30.,15.,10.))[(n//6)%3]);struct.pack_into('<3f',f,q+0xbc,*(rng.uniform(-500.,500.) for _ in range(3)))
  struct.pack_into('<f',f,q+0xc8,0.);f[q+0xcc]=n%2;f[q+0xcd]=(n//3)%2;struct.pack_into('<2f',f,q+0xd0,(0.,.5,1.)[(n//10)%3],(0.,.000001,.001)[(n//30)%3])
  struct.pack_into('<24f',f,552,*[11.+i*.125 for i in range(24)]);struct.pack_into('<2I',f,648,(n//60)%2,(n//120)%2);yield bytes(f)

def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);tool=ref.parent/'tools';out=ROOT/'outputs/seeker-cm';_,Budget=references(ref);budget=Budget(out,'radar-finite-frame-validation');oracle=RadarFrameOracle(ref,binary)
 fixtures=bytearray();answers=bytearray();n=0;accepted=0
 for f in corpus():
  result=oracle.evaluate_radar_frame(f);answers.extend(result);fixtures.extend(f);n+=1;accepted+=struct.unpack_from('<I',result)[0]
  if n==64 and (len(fixtures)+len(answers))*128>25000000:raise ValueError('Pilot exceeds budget')
  if n%1024==0:print(json.dumps({'original_cases':n}),flush=True)
 for name,data in [('radar-frame-fixtures.bin',fixtures),('radar-frame-expected.bin',answers)]:budget.write(out/name,lambda f,d=data:f.write(d),kind='diagnostic')
 avx_calls=oracle.native_math.exp_calls if oracle.native_math else 0
 if oracle.native_math:oracle.native_math.close()
 src=ROOT/'fm-port/seeker-cm';flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno'];checks={}
 def run(label,args,env=None):
  r=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':r.returncode,'stdout':r.stdout[-4000:],'stderr':r.stderr[-4000:]};return r.returncode==0
 if run('native_build',['wsl.exe','--exec','g++',*flags,wsl(src/'tools/radar_frame_driver.cpp'),'-o',wsl(out/'radar-frame-native')]):run('native',['wsl.exe','--exec',wsl(out/'radar-frame-native'),wsl(out/'radar-frame-fixtures.bin'),wsl(out/'radar-frame-expected.bin')])
 lib=tool/'emsdk/upstream/emscripten/cache/sysroot/lib/wasm32-emscripten'
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/radar_frame_driver.cpp'),str(lib/'libc.a'),str(lib/'libcompiler_rt.a'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/'radar-frame.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),'radar-frame','656','100',str(tool/'live-browser/node_modules/playwright')],env)
 report={'cases':n,'accepted':accepted,'rejected':n-accepted,'checks':checks,'native_avx_exp_calls':avx_calls,'diagnostic_services':oracle.reports,'scope':'Complete current finite radar return-frame numeric function; active/passive, co-located/separate transmitter-receiver, multipath and optional Doppler width; original finite child and exp instructions. Scene, clutter and association supplied/excluded.',
  'original_code_sha256':oracle.hashes,'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),
  'sources':{str(p.relative_to(ROOT)):sha(p) for p in (src/'radar_frame.h',src/'finite_response.h',src/'response_math.h',src/'tools/radar_frame_driver.cpp',src/'tools/radar_frame_oracle.py',src/'tools/native_power_windows.py',Path(__file__))},
  'status':'pass' if len(checks)==4 and all(c['code']==0 for c in checks.values()) else 'fail'}
 budget.json(out/'radar-frame-validation.json',report);print(json.dumps(report));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
