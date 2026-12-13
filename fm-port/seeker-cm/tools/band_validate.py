"""Current original-code optical band service comparison, with callback order."""
import hashlib,json,os,random,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from band_oracle import BandOracle,START,END
from validate import wsl

def corpus():
 rng=random.Random(0x26107114415)
 for i in range(4096):
  f=bytearray(652)
  gains=[(0.,.000049,.00005,.2,1.,4.)[(i+j)%6] for j in range(10)]
  struct.pack_into('<12fII',f,0,*gains,(0.,.25,.998,.999,1.)[(i//3)%5],.8,4,(0,4,0x800)[i%3]);f[56]=i%2
  frames=[(1,0,0,0,1,0,0,0,1),(1,.1,0,0,1,.2,.1,0,1),(.9,0,.1,0,1,0,-.1,0,.9)]
  struct.pack_into('<12f2fii',f,60,*frames[i%3],20.,50.,-30.,10.,10.02,(-1,0,3,7)[(i//4)%4],(-1,0,1,3,7)[(i//16)%5])
  struct.pack_into('<f4B',f,124,5.,(0,1,2)[(i//80)%3],(0,1,2)[(i//240)%3],(0,1,2)[(i//720)%3],0x5a)
  struct.pack_into('<9fI',f,132,1.,2.,3.,4.,5.,6.,7.,8.,9.,0xabcdef01)
  for j in range(10):
   strength=(0.,.5,1.,1.0001,2.,8.)[(i+j)%6]
   if i%7==0:strength=2.
   if i%11==0:strength=0.
   struct.pack_into('<I9f',f,172+j*40,(i+j)%4!=0,1.,.05*(j-5),.03*j,100.+j,strength,j*.001,10.+j,20.+j,30.+j)
  for j in range(4):struct.pack_into('<4f',f,572+j*16,1.,rng.uniform(-.1,.1),rng.uniform(-.1,.1),100.+j*10)
  struct.pack_into('<4I',f,636,(0,1,2,4)[(i//9)%4],(0,0xffffffff,0b10101,0b01010)[(i//36)%4],(i//144)%2,0)
  yield bytes(f)

def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);tool=ref.parent/'tools';out=ROOT/'outputs/seeker-cm'
 _,Budget=references(ref);budget=Budget(out,'optical-band-validation');oracle=BandOracle(ref,binary)
 fixtures=bytearray();answers=bytearray();counters=[0]*5;n=0
 for f in corpus():
  result=oracle.evaluate_band(f);fixtures.extend(f);answers.extend(result);n+=1
  for i,v in enumerate(oracle.counters):counters[i]+=v
  if n==64 and (len(fixtures)+len(answers))*64>25000000:raise ValueError('Pilot exceeds budget')
 for name,data in [('band-fixtures.bin',fixtures),('band-expected.bin',answers)]:budget.write(out/name,lambda f,d=data:f.write(d),kind='diagnostic')
 src=ROOT/'fm-port/seeker-cm';flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno'];checks={}
 def run(label,args,env=None):
  r=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':r.returncode,'stdout':r.stdout[-4000:],'stderr':r.stderr[-4000:]};return r.returncode==0
 if run('native_build',['wsl.exe','--','g++',*flags,wsl(src/'tools/band_driver.cpp'),'-o',wsl(out/'band-native')]):run('native',['wsl.exe','--',wsl(out/'band-native'),wsl(out/'band-fixtures.bin'),wsl(out/'band-expected.bin')])
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/band_driver.cpp'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/'band.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),'band','652','84',str(tool/'live-browser/node_modules/playwright')],env)
 report={'cases':n,'checks':checks,'service_counters':dict(zip(('candidate','part_count','part_direction','ray','visibility'),counters)),
  'scope':'Full 144150e80 with explicit candidate/geometry/visibility services, callback arguments and order compared',
  'original_code_sha256':hashlib.sha256(oracle.code).hexdigest(),'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),
  'sources':{str(p.relative_to(ROOT)):sha(p) for p in (src/'optical_band.h',src/'tools/band_driver.cpp',src/'tools/band_oracle.py',Path(__file__),src/'tools/component_check.cjs')},
  'status':'pass' if len(checks)==4 and all(c['code']==0 for c in checks.values()) else 'fail'}
 budget.json(out/'band-validation.json',report);print(json.dumps(report));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
