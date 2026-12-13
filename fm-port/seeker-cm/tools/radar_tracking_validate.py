"""Grouped current radar filter/designation check. Run only in the root's end batch."""
import hashlib,json,os,random,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from radar_tracking_oracle import RadarTrackingOracle
from validate import wsl

def corpus():
 rng=random.Random(0x261069144157ee0)
 def base(n):
  f=bytearray(384);shared=[1.2,.5,.7,0.,0.,.8,.85,.2,(0.,.02,1.,20.)[n%4]]
  struct.pack_into('<9f',f,0,*shared)
  for axis in range(2):
   offset=36+axis*44;present=(n>>(axis+1))%3
   f[offset]=present
   low,high,width=(-100.,20000.,1000.) if not axis else (-3000.,3000.,20.)
   alpha=(.8,1.)[n%2] if not axis else (.15,.2,.25,.8,1.)[n%5]
   beta=(.05,.2,1.)[n%3] if not axis else (.02,.03,.05,1.)[n%4]
   struct.pack_into('<10f',f,offset+4,low,high,width,alpha,beta,100.,250.,1.,high+high,width*.1)
  vals=[rng.uniform(-.6,.6),rng.uniform(-.6,.6),1.,0.,0.,.01,-.02,.03]
  struct.pack_into('<8f',f,124,*vals);struct.pack_into('<f',f,156,(0.,1/48.,.25,2.)[n%4]);f[160]=n%2;f[161]=(n//2)%2
  f[162:164]=b'\x69\x69';struct.pack_into('<2f',f,164,5000.,-150.);f[172]=(n//4)%2;f[173:176]=b'\x69'*3
  struct.pack_into('<2fiIif',f,176,200.,5.,123,n%2,456,7.);struct.pack_into('<f',f,200,3.);f[204:208]=bytes([n%2,(n//2)%2,0x69,0x69]);struct.pack_into('<f',f,208,.75)
  q=((0.,0.,0.,1.),(.1,.2,.3,.9),(0.,.6,0.,.8),(0.,0.,0.,0.))[n%4];struct.pack_into('<4f',f,212,*q)
  m=(1.,rng.uniform(-.1,.1),rng.uniform(-.1,.1));struct.pack_into('<3f',f,228,*m)
  struct.pack_into('<4f',f,240,rng.choice([-1000.,0.,4900.,5000.,10000.,30000.]),rng.choice([-4000.,-100.,200.,250.,4000.]),(1/48.,.00001,.125)[n%3],(.5,1.,2.)[(n//3)%3])
  struct.pack_into('<3I',f,256,0,(n//9)%2,(n//18)%2);struct.pack_into('<5f',f,268,12.,-13.,14.,-15.,16.);struct.pack_into('<IfI',f,288,(n//36)%2,.25,n%3)
  struct.pack_into('<7f',f,300,0.,1000.,0.,250.,-2.,3.,10.)
  f[328]=1;struct.pack_into('<6f',f,332,*m,.01,-.02,.03);f[356]=(n//3)%3;struct.pack_into('<f',f,360,rng.choice([-60000.,0.,5000.,60000.]));f[364]=(n//9)%3;struct.pack_into('<fi',f,368,rng.choice([-9000.,0.,200.,9000.]),(-1,789)[n%2]);return f
 for n in range(384):yield bytes(base(n))
 for kind in (1,2,3):
  for n in range(64):
   f=base(n);struct.pack_into('<I',f,256,kind);yield bytes(f)
 for n in range(64):
  f=base(n);struct.pack_into('<I',f,256,4)
  x=rng.choice([-0.,0.,1.,-1.,1e30,-1e30,1e-30,-1e-30,rng.uniform(-1e6,1e6)])
  y=rng.choice([1.,-1.,10000.,-3000.,1e-30,1e30]);struct.pack_into('<2f',f,240,x,y);yield bytes(f)

def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);out=ROOT/'outputs/seeker-cm';src=ROOT/'fm-port/seeker-cm';tool=ref.parent/'tools';_,Budget=references(ref)
 plan=json.loads((out/'connected-mechanisms-plan.json').read_text());ledger=json.loads((out/'.benchmark-output.json').read_text())
 if ledger['total_limit']!=plan['ceiling_bytes']:raise ValueError('Wait for root to restore the retained workstream ceiling after Ghidra')
 budget=Budget(out,'radar-tracking-validation',limits={'summary':1000000,'diagnostic':25000000,'total':plan['ceiling_bytes']},reason=plan['purpose']);oracle=RadarTrackingOracle(ref,binary)
 fixtures=bytearray();answers=bytearray();counts={}
 try:
  for f in corpus():
   result=oracle.evaluate_radar(f);fixtures.extend(f);answers.extend(result);kind=struct.unpack_from('<I',f,256)[0];counts[str(kind)]=counts.get(str(kind),0)+1
   if len(fixtures)+len(answers)>500000:raise ValueError('Radar tracking retained corpus ceiling')
 finally:
  if oracle.radar_math:oracle.radar_math.close()
 for name,data in [('radar-tracking-fixtures.bin',fixtures),('radar-tracking-expected.bin',answers)]:
  if not budget.write(out/name,lambda stream,d=data:stream.write(d),kind='diagnostic'):raise ValueError('Radar tracking evidence not retained')
 flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno'];checks={}
 def run(label,args,env=None):
  r=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':r.returncode,'stdout':r.stdout[-6000:],'stderr':r.stderr[-4000:]};return r.returncode==0
 if run('native_build',['wsl.exe','--exec','g++',*flags,wsl(src/'tools/radar_tracking_driver.cpp'),'-o',wsl(out/'radar-tracking-native')]):run('native',['wsl.exe','--exec',wsl(out/'radar-tracking-native'),wsl(out/'radar-tracking-fixtures.bin'),wsl(out/'radar-tracking-expected.bin')])
 lib=tool/'emsdk/upstream/emscripten/cache/sysroot/lib/wasm32-emscripten'
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/radar_tracking_driver.cpp'),str(lib/'libc.a'),str(lib/'libcompiler_rt.a'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/'radar-tracking.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),'radar-tracking','384','116',str(tool/'live-browser/node_modules/playwright')],env)
 report={'status':'pass' if len(checks)==4 and all(v['code']==0 for v in checks.values()) else 'fail','cases':len(fixtures)//384,'case_kinds':counts,'checks':checks,'pilot_bytes':500,'corpus_bytes':len(fixtures)+len(answers),'original_code_sha256':oracle.hashes,
  'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),
  'scope':'Current complete measurement/coast/activation/designation numeric functions with original shared angular calls and AL result. Both scalar power dispatches in ordinary domains, native fmod, defined state and preserved outputs. Supplied loaded properties; full observation and mode manager separate.',
  'sources':{str(p.relative_to(ROOT)):sha(p) for p in (src/'radar_tracking.h',src/'radar_support.h',src/'radar_support_math.h',src/'seeker_filter.h',src/'seeker_designation.h',src/'tools/radar_tracking_driver.cpp',src/'tools/radar_tracking_oracle.py',Path(__file__))}}
 budget.json(out/'radar-tracking-validation.json',report);print(json.dumps({'status':report['status'],'cases':report['cases'],'checks':checks}));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
