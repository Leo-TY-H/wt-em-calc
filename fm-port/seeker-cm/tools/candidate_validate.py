import hashlib,json,os,random,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from candidate_oracle import CandidateOracle
from validate import wsl

def corpus():
 rng=random.Random(0x2610714414)
 for n in range(4096):
  f=bytearray(276);distance=(-100.,5.,100.,1000.,10000.,30000.)[n%6]
  q=((0.,0.,0.,1.),(.1,.2,.3,.9),(0.,0.,0.,0.),(0.,.6,0.,.8))[(n//6)%4]
  struct.pack_into('<10f',f,0,20.+distance,2000.+rng.uniform(-30,30),-30.+rng.uniform(-50,50),0.,0.,0.,*q)
  struct.pack_into('<6f',f,40,-4.,-2.,-1.,4.,2.,1.);struct.pack_into('<6f',f,64,-5.,-3.,-2.,5.,3.,2.)
  frame=((1.,0.,0.,0.,1.,0.,0.,0.,1.),(1.,.1,0.,0.,1.,.2,.1,0.,1.))[(n//24)%2]
  struct.pack_into('<12f',f,88,*frame,20.,2000.,-30.)
  struct.pack_into('<II5fII',f,136,4,1<<((n//48)%10),(.99,.9,.5)[(n//480)%3],(0.,.5,1.,20.)[(n//12)%4],.01,10.,10.02,(n//3)%2,(n//7)%2)
  signal=(0.,1000.,30000.,1e7)[(n//2)%4]
  struct.pack_into('<13fII',f,172,signal,.8,.1,.2,0.,0.,0.,0.,10.,20.,30.,0.,0.,4,0)
  struct.pack_into('<fI',f,232,(0.,.25,1.)[(n//96)%3],n%2)
  struct.pack_into('<9f',f,240,*[float(i+1) for i in range(9)])
  yield bytes(f)

def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);tool=ref.parent/'tools';out=ROOT/'outputs/seeker-cm'
 _,Budget=references(ref);budget=Budget(out,'optical-candidate-validation');oracle=CandidateOracle(ref,binary)
 fixtures=bytearray();answers=bytearray();accepted=0;signatures=0;n=0
 for f in corpus():
  result=oracle.evaluate_candidate(f);fixtures.extend(f);answers.extend(result);accepted+=struct.unpack_from('<I',result)[0];n+=1;signatures+=oracle.signature_calls
  if n==64 and (len(fixtures)+len(answers))*64>25000000:raise ValueError('Pilot exceeds budget')
 for name,data in [('candidate-fixtures.bin',fixtures),('candidate-expected.bin',answers)]:budget.write(out/name,lambda f,d=data:f.write(d),kind='diagnostic')
 native_exp_calls=oracle.native_math.exp_calls if oracle.native_math else 0
 if oracle.native_math:oracle.native_math.close()
 src=ROOT/'fm-port/seeker-cm';flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno'];checks={}
 def run(label,args,env=None):
  r=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':r.returncode,'stdout':r.stdout[-4000:],'stderr':r.stderr[-4000:]};return r.returncode==0
 if run('native_build',['wsl.exe','--','g++',*flags,wsl(src/'tools/candidate_driver.cpp'),'-o',wsl(out/'candidate-native')]):run('native',['wsl.exe','--',wsl(out/'candidate-native'),wsl(out/'candidate-fixtures.bin'),wsl(out/'candidate-expected.bin')])
 lib=tool/'emsdk/upstream/emscripten/cache/sysroot/lib/wasm32-emscripten'
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/candidate_driver.cpp'),str(lib/'libc.a'),str(lib/'libcompiler_rt.a'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/'candidate.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),'candidate','276','48',str(tool/'live-browser/node_modules/playwright')],env)
 report={'cases':n,'accepted':accepted,'rejected':n-accepted,'signature_calls':signatures,'checks':checks,'native_avx_exp_calls':native_exp_calls,
  'scope':'Full current finite candidate plus finite response; pose, bounds and signature services explicit; complete signature request and callback order compared',
  'original_code_sha256':oracle.hashes,'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),
  'sources':{str(p.relative_to(ROOT)):sha(p) for p in (src/'optical_candidate.h',src/'finite_response.h',src/'response_math.h',src/'tools/candidate_driver.cpp',src/'tools/candidate_oracle.py',src/'tools/finite_oracle.py',Path(__file__))},
  'status':'pass' if len(checks)==4 and all(c['code']==0 for c in checks.values()) else 'fail'}
 budget.json(out/'candidate-validation.json',report);print(json.dumps(report));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
