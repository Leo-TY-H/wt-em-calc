import hashlib,json,os,random,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from modes_oracle import ModesOracle
from validate import wsl

def corpus():
 rng=random.Random(0x2610694151df0)
 for n in range(8192):
  f=bytearray(572);struct.pack_into('<I',f,0,4)
  for off,value in ((0x34,.1),(0x38,.10016742),(0x5c,.01),(0xa8,.5),(0xac,.25)):struct.pack_into('<f',f,off,value)
  struct.pack_into('<HHH',f,0x7e,(0,32,64,96)[(n//10)%4],(0,32,64,96)[(n//40)%4],0)
  struct.pack_into('<9f',f,0x84,.8,.4854,.3,.15,-.1,2.,.85,.2,20.)
  state=184;f[state+8]=1;struct.pack_into('<8f',f,state+12,(-.3,0.,.1,.3)[(n//160)%4],(.3,0.,-.1)[(n//640)%3],.8,.2,-.3,-.1,.2,-.3)
  struct.pack_into('<4f',f,state+44,.02,.03,(0.,.25,.5,.75)[(n//3)%4],(0.,-1.,100.)[(n//12)%3]);f[state+60]=(n//36)%2
  struct.pack_into('<3fI',f,state+64,20.,30.,40.,17);f[state+80]=1;f[state+81]=255;struct.pack_into('<fif',f,state+84,.04,42,4.98);f[state+96:state+100]=bytes((1,1,1,0x6c));struct.pack_into('<I',f,state+100,3)
  q=((0.,0.,0.,1.),(.1,.2,.3,.9),(0.,0.,0.,0.),(-.4,.3,-.2,.7))[(n//1920)%4]
  dt=(-.1,0.,.000001,.02,1./48.,.1)[(n//7)%6]
  for off,time in ((288,5.),(332,5.+dt)):struct.pack_into('<11f',f,off,20.,2000.,-30.,*q,100.,0.,0.,time)
  struct.pack_into('<I6f',f,376,(0,5,6,31,32,255)[(n//2)%6],1.,.2,-.1,.3,-.2,.1)
  struct.pack_into('<6If2fi',f,404,n%10,(0,32,64,0x80000000)[(n//320)%4],(n//4)%2,(n//8)%2,(n//16)%2,(n//32)%2,(-1.,.01,1.)[(n//64)%3],.91,-.82,2)
  struct.pack_into('<I3ffIf3fffIiII',f,444,(n//17)%2,1.,rng.uniform(-.2,.2),rng.uniform(-.2,.2),2.3,(n//11)%2,(-1.,0.,1.,1000.)[(n//22)%4],3.,4.,5.,.07,5.02,0x4a000101,77,4,(n//88)%4)
  for j in range(8):struct.pack_into('<if',f,508+j*8,1000+j,j*.125)
  yield bytes(f)

def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);tool=ref.parent/'tools';out=ROOT/'outputs/seeker-cm'
 _,Budget=references(ref);budget=Budget(out,'optical-modes-validation');oracle=ModesOracle(ref,binary)
 fixtures=bytearray();answers=bytearray();n=0;calls=0;tracking=0
 for f in corpus():
  result=oracle.evaluate_modes(f);answers.extend(result);fixtures.extend(f);n+=1;calls+=oracle.calls;tracking+=struct.unpack_from('<I',result,124)[0]
  if n==64 and (len(fixtures)+len(answers))*128>25000000:raise ValueError('Pilot exceeds budget')
  if n%1024==0:print(json.dumps({'original_cases':n}),flush=True)
 for name,data in [('modes-fixtures.bin',fixtures),('modes-expected.bin',answers)]:budget.write(out/name,lambda f,d=data:f.write(d),kind='diagnostic')
 src=ROOT/'fm-port/seeker-cm';flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno'];checks={}
 def run(label,args,env=None):
  r=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':r.returncode,'stdout':r.stdout[-4000:],'stderr':r.stderr[-4000:]};return r.returncode==0
 if run('native_build',['wsl.exe','--','g++',*flags,wsl(src/'tools/modes_driver.cpp'),'-o',wsl(out/'modes-native')]):run('native',['wsl.exe','--',wsl(out/'modes-native'),wsl(out/'modes-fixtures.bin'),wsl(out/'modes-expected.bin')])
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/modes_driver.cpp'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/'modes.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),'modes','572','336',str(tool/'live-browser/node_modules/playwright')],env)
 report={'cases':n,'observer_calls':calls,'tracking':tracking,'checks':checks,'scope':'Complete ordinary optical mode paths 0..8 and unknown-mode return; actual designation/reseed/boresight/filter/slew child instructions; surface disabled and no wide spiral scan; observation supplied with full state/argument trace',
  'original_code_sha256':oracle.hashes,'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),
  'sources':{str(p.relative_to(ROOT)):sha(p) for p in (src/'optical_modes.h',src/'seeker_designation.h',src/'seeker_filter.h',src/'optical_frame.h',src/'tools/modes_driver.cpp',src/'tools/modes_oracle.py',Path(__file__))},
  'status':'pass' if len(checks)==4 and all(c['code']==0 for c in checks.values()) else 'fail'}
 budget.json(out/'modes-validation.json',report);print(json.dumps(report));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
