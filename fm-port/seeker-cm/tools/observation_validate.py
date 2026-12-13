import hashlib,json,os,random,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from observation_oracle import ObservationOracle
from validate import wsl

def corpus():
 rng=random.Random(0x2610711441)
 for n in range(4096):
  f=bytearray(1116)
  def fp(off,value):struct.pack_into('<f',f,off,value)
  struct.pack_into('<I',f,0,4)
  for off,v in ((0x30,.99),(0x34,.14106736),(0x3c,10000.),(0x40,1000.),(0x48,1.),(0x60,(0.,.1,1.)[n%3]),(0x68,(0.,.1,.5,1.)[(n//3)%4]),(0x6c,(0.,.02,.04,.08)[(n//12)%4]),(0xa8,1.)):fp(off,v)
  struct.pack_into('<I',f,0x64,4);f[0x4c]=f[0x4d]=f[0xb0]=1
  state=184;f[state+8]=1;fp(state+12,rng.uniform(-.05,.05));fp(state+16,rng.uniform(-.05,.05))
  fp(state+44,(.01,.03,.2)[(n//48)%3]);fp(state+48,(.02,.04,.2)[(n//144)%3]);fp(state+52,(0.,.5,1.,2.)[(n//432)%4]);fp(state+56,900.)
  struct.pack_into('<i',f,state+76,-1);f[state+81]=255;fp(state+84,(0.,.01,.02,.03)[(n//2)%4]);struct.pack_into('<i',f,state+88,42);fp(state+92,5.);f[state+99]=0x5a
  q=((0.,0.,0.,1.),(.1,.2,.3,.9),(0.,0.,0.,0.))[(n//1728)%3]
  struct.pack_into('<11f',f,288,20.,2000.,-30.,*q,0.,0.,0.,10.02)
  struct.pack_into('<fIiI',f,332,(1./48.,.01)[n%2],(n//7)%2,-1,(0,1,2,4,8,12,16)[(n//13)%7])
  for i in range(16):
   direction=(1.,rng.uniform(-.1,.1),rng.uniform(-.1,.1));strength=(.5,1.,2.,4.)[(n+i)%4]
   struct.pack_into('<I9fIi',f,348+i*48,(n+i)%5!=0,*direction,100.+i*10,strength,(0.,.0001,.001)[i%3],float(i),float(i+1),float(i+2),1<<(i%3),1000+i)
  yield bytes(f)

def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);tool=ref.parent/'tools';out=ROOT/'outputs/seeker-cm'
 _,Budget=references(ref);budget=Budget(out,'optical-observation-validation');oracle=ObservationOracle(ref,binary)
 fixtures=bytearray();answers=bytearray();n=0;accepted=0;counts=[0]*4
 for f in corpus():
  result=oracle.evaluate_observation(f);answers.extend(result);fixtures.extend(f);n+=1;accepted+=struct.unpack_from('<I',result,108)[0]
  for i,v in enumerate((oracle.queries,oracle.samples,oracle.ids,oracle.frees)):counts[i]+=v
  if n==64 and (len(fixtures)+len(answers))*64>25000000:raise ValueError('Pilot exceeds budget')
  if n%512==0:print(json.dumps({'original_cases':n}),flush=True)
 for name,data in [('observation-fixtures.bin',fixtures),('observation-expected.bin',answers)]:budget.write(out/name,lambda f,d=data:f.write(d),kind='diagnostic')
 src=ROOT/'fm-port/seeker-cm';flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno'];checks={}
 def run(label,args,env=None):
  r=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':r.returncode,'stdout':r.stdout[-4000:],'stderr':r.stderr[-4000:]};return r.returncode==0
 if run('native_build',['wsl.exe','--','g++',*flags,wsl(src/'tools/observation_driver.cpp'),'-o',wsl(out/'observation-native')]):run('native',['wsl.exe','--',wsl(out/'observation-native'),wsl(out/'observation-fixtures.bin'),wsl(out/'observation-expected.bin')])
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/observation_driver.cpp'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/'observation.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),'observation','1116','212',str(tool/'live-browser/node_modules/playwright')],env)
 report={'cases':n,'accepted':accepted,'rejected':n-accepted,'service_counts':dict(zip(('query','band','identity','free'),counts)),'checks':checks,
  'scope':'Current complete observer with supplied ordered query/band services, no ambient/Sun object, unclustered IR, no cached surface; numerical aggregation and persistent state/output bytes',
  'property_pointer':'Checked preserved then canonicalized to fixture reference identity',
  'original_code_sha256':oracle.hashes,'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),
  'sources':{str(p.relative_to(ROOT)):sha(p) for p in (src/'optical_observation.h',src/'optical_frame.h',src/'tools/observation_driver.cpp',src/'tools/observation_oracle.py',Path(__file__))},
  'status':'pass' if len(checks)==4 and all(c['code']==0 for c in checks.values()) else 'fail'}
 budget.json(out/'observation-validation.json',report);print(json.dumps(report));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
