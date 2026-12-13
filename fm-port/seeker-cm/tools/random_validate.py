import hashlib,json,os,random,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from random_oracle import RandomOracle
from validate import wsl

def corpus():
 rng=random.Random(0x2610694151960)
 for n in range(8192):
  f=bytearray(348);struct.pack_into('<f',f,0x58,(0.,.1,2.)[(n//3)%3]);struct.pack_into('<9f',f,0x84,.8,.4854,.3,.15,-.1,2.,.85,.2,20.)
  state=184;f[state+8]=(n//9)%2;f[state+60]=n%3;struct.pack_into('<8f',f,state+12,.1,-.2,.8,.2,-.3,-.1,.2,-.3)
  length=(0.,1.,1.0000001192092896,10.,1000.)[(n//18)%5];origin=(0.,0.,0.) if n%4 else (20.,2000.,-30.)
  struct.pack_into('<3f',f,state+64,origin[0]+length,origin[1],origin[2]);struct.pack_into('<I',f,state+100,0x6a7b8c9d)
  q=((0.,0.,0.,1.),(.1,.2,.3,.9),(0.,0.,0.,0.),(-.4,.3,-.2,.7))[(n//90)%4]
  struct.pack_into('<11f',f,288,*origin,*q,rng.uniform(-200,200),rng.uniform(-200,200),rng.uniform(-200,200),5.)
  seed=(0,1,0xffffffff,0x9e3779b9,rng.getrandbits(32))[(n//360)%5]
  struct.pack_into('<II2f',f,332,seed,(n//2)%2,(0.,.5,50.,2000.)[(n//720)%4],(.0,.1,1.)[(n//1440)%3]);yield bytes(f)

def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);tool=ref.parent/'tools';out=ROOT/'outputs/seeker-cm';_,Budget=references(ref);budget=Budget(out,'optical-random-validation');oracle=RandomOracle(ref,binary)
 fixtures=bytearray();answers=bytearray();n=0;rays=0;draws=0
 for f in corpus():
  result=oracle.evaluate_random(f);answers.extend(result);fixtures.extend(f);n+=1;rays+=oracle.rays;draws+=4 if f[244]==1 else 1
  if n==64 and (len(fixtures)+len(answers))*128>25000000:raise ValueError('Pilot exceeds budget')
 for name,data in [('random-fixtures.bin',fixtures),('random-expected.bin',answers)]:budget.write(out/name,lambda f,d=data:f.write(d),kind='diagnostic')
 src=ROOT/'fm-port/seeker-cm';flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno'];checks={}
 def run(label,args,env=None):
  r=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':r.returncode,'stdout':r.stdout[-4000:],'stderr':r.stderr[-4000:]};return r.returncode==0
 if run('native_build',['wsl.exe','--exec','g++',*flags,wsl(src/'tools/random_driver.cpp'),'-o',wsl(out/'random-native')]):run('native',['wsl.exe','--exec',wsl(out/'random-native'),wsl(out/'random-fixtures.bin'),wsl(out/'random-expected.bin')])
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/random_driver.cpp'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/'random.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),'random','348','144',str(tool/'live-browser/node_modules/playwright')],env)
 report={'cases':n,'seed_advances':draws,'ray_calls':rays,'checks':checks,'scope':'Complete optical hint/point jitter function with explicit external seed and ray service; actual designation/boresight/atan instructions. Compares complete state, next seed and ray arguments. Initial seed creation and parent invocation schedule are not certified.',
  'original_code_sha256':oracle.hashes,'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),
  'sources':{str(p.relative_to(ROOT)):sha(p) for p in (src/'seeker_random.h',src/'seeker_designation.h',src/'optical_modes.h',src/'tools/random_driver.cpp',src/'tools/random_oracle.py',Path(__file__))},
  'status':'pass' if len(checks)==4 and all(c['code']==0 for c in checks.values()) else 'fail'}
 budget.json(out/'random-validation.json',report);print(json.dumps(report));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
