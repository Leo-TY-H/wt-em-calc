import hashlib,json,os,random,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from designation_oracle import DesignationOracle
from validate import wsl

def corpus():
 rng=random.Random(0x26106934f14b0)
 for n in range(8192):
  f=bytearray(112);limit=(0.,.01,.3,1.,3.)[(n//3)%5]
  struct.pack_into('<9f',f,0,2.,-.5,limit,.1,.2,3.,.85,.2,100.)
  angles=(0.,limit,-limit,limit*.999,limit*1.001,-limit*.999)[(n//15)%6]
  struct.pack_into('<8f',f,36,angles,(0.,limit,-limit)[(n//90)%3],1.,.2,.3,-1.,2.,-3.)
  struct.pack_into('<4f',f,68,*((0.,0.,0.,1.),(.1,.2,.3,.9),(0.,0.,0.,0.),(-.4,.3,-.2,.7))[(n//270)%4])
  directions=((1.,0.,0.),(0.,0.,0.),(-1.,-0.,0.),(-1.,0.,-0.),(0.,1.,0.),(0.,0.,1.),(.7,.2,-.3))
  d=directions[(n//1080)%7] if n%4 else tuple(rng.uniform(-2.,2.) for _ in range(3))
  struct.pack_into('<3f',f,84,*d);struct.pack_into('<3f',f,96,*(rng.uniform(-30.,30.) for _ in range(3)));struct.pack_into('<I',f,108,n%3)
  yield bytes(f)

def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);tool=ref.parent/'tools';out=ROOT/'outputs/seeker-cm'
 _,Budget=references(ref);budget=Budget(out,'seeker-designation-validation');oracle=DesignationOracle(ref,binary)
 fixtures=bytearray();answers=bytearray();n=0;accepted=0
 for f in corpus():
  result=oracle.evaluate_designation(f);answers.extend(result);fixtures.extend(f);n+=1;accepted+=struct.unpack_from('<I',result,32)[0]
  if n==64 and (len(fixtures)+len(answers))*128>25000000:raise ValueError('Pilot exceeds budget')
 for name,data in [('designation-fixtures.bin',fixtures),('designation-expected.bin',answers)]:budget.write(out/name,lambda f,d=data:f.write(d),kind='diagnostic')
 src=ROOT/'fm-port/seeker-cm';flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno'];checks={}
 def run(label,args,env=None):
  r=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':r.returncode,'stdout':r.stdout[-4000:],'stderr':r.stderr[-4000:]};return r.returncode==0
 if run('native_build',['wsl.exe','--','g++',*flags,wsl(src/'tools/designation_driver.cpp'),'-o',wsl(out/'designation-native')]):run('native',['wsl.exe','--',wsl(out/'designation-native'),wsl(out/'designation-fixtures.bin'),wsl(out/'designation-expected.bin')])
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/designation_driver.cpp'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/'designation.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),'designation','112','36',str(tool/'live-browser/node_modules/playwright')],env)
 report={'cases':n,'accepted_designations':accepted,'checks':checks,'scope':'Complete designation and reseed routines with actual boresight and atan instructions; finite inputs, both prior-angle and requested-angle admission branches',
  'original_code_sha256':oracle.hashes,'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),
  'sources':{str(p.relative_to(ROOT)):sha(p) for p in (src/'seeker_designation.h',src/'seeker_filter.h',src/'optical_frame.h',src/'tools/designation_driver.cpp',src/'tools/designation_oracle.py',Path(__file__))},
  'status':'pass' if len(checks)==4 and all(c['code']==0 for c in checks.values()) else 'fail'}
 budget.json(out/'designation-validation.json',report);print(json.dumps(report));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
