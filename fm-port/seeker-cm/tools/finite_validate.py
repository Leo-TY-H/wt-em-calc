import hashlib,json,os,random,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from finite_oracle import FiniteOracle
from validate import wsl

def corpus():
 rng=random.Random(0x2610713434)
 for n in range(4096):
  p=[0.]*48
  frames=[(1.,0.,0.,0.,1.,0.,0.,0.,1.),(1.,.1,0.,0.,1.,.2,.1,0.,1.)]
  p[:12]=[*frames[n%2],20.,(0.,50.,2000.)[(n//2)%3],-30.]
  p[12:18]=[.99,(1.,30.,1000000.)[(n//6)%3],(.0,.2)[(n//18)%2],1.,.4,.6]
  p[18:24]=[.95,20.,.05,1.,.3,.8];p[24]=1.;p[26]=(0.,1.)[(n//36)%2]
  distance=(-100.,5.,9.99,10.,100.,1000.,10000.,100000.)[(n//72)%8]
  p[27:30]=[p[9]+distance,p[10]+rng.uniform(-10.,30.),p[11]+rng.uniform(-50.,50.)]
  p[30:34]=((0.,0.,0.,1.),(.1,.2,.3,.9),(0.,0.,0.,0.))[(n//576)%3]
  p[34]=p[28];p[35:38]=[rng.uniform(-2,2) for _ in range(3)]
  p[38:41]=[(0.,2.,20.)[(n+j)%3] for j in range(3)];p[41]=1.;p[42]=(0.,.0000001)[n%2]
  p[44:48]=[50.,500.,.5,.0001]
  packet=bytearray(struct.pack('<48f',*p));packet[0x64]=(n//3)%2;packet[0xac]=(n//11)%2
  yield bytes(packet)+b'\xa5'*64+struct.pack('<I',(n//7)%2)

def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);tool=ref.parent/'tools';out=ROOT/'outputs/seeker-cm'
 _,Budget=references(ref);budget=Budget(out,'finite-response-validation');oracle=FiniteOracle(ref,binary)
 fixtures=bytearray();answers=bytearray();accepted=0;n=0
 for f in corpus():
  result=oracle.evaluate_finite(f);fixtures.extend(f);answers.extend(result);accepted+=struct.unpack_from('<I',result)[0];n+=1
  if n==64 and (len(fixtures)+len(answers))*64>25000000:raise ValueError('Pilot exceeds budget')
 for name,data in [('finite-fixtures.bin',fixtures),('finite-expected.bin',answers)]:budget.write(out/name,lambda f,d=data:f.write(d),kind='diagnostic')
 native_exp_calls=oracle.native_math.exp_calls if oracle.native_math else 0
 if oracle.native_math:oracle.native_math.close()
 src=ROOT/'fm-port/seeker-cm';flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno'];checks={}
 def run(label,args,env=None):
  r=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':r.returncode,'stdout':r.stdout[-4000:],'stderr':r.stderr[-4000:]};return r.returncode==0
 if run('native_build',['wsl.exe','--','g++',*flags,wsl(src/'tools/finite_driver.cpp'),'-o',wsl(out/'finite-native')]):run('native',['wsl.exe','--',wsl(out/'finite-native'),wsl(out/'finite-fixtures.bin'),wsl(out/'finite-expected.bin')])
 lib=tool/'emsdk/upstream/emscripten/cache/sysroot/lib/wasm32-emscripten'
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/finite_driver.cpp'),str(lib/'libc.a'),str(lib/'libcompiler_rt.a'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/'finite.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),'finite','260','68',str(tool/'live-browser/node_modules/playwright')],env)
 report={'cases':n,'accepted':accepted,'rejected':n-accepted,'checks':checks,'native_avx_exp_calls':native_exp_calls,'error_report_calls':oracle.reports,'floating_flag_service_calls':oracle.flags,
  'scope':'Full current finite response, SSE and AVX exp; original numeric instructions and success-only writes; CRT diagnostic and floating status services supplied, not compared',
  'original_code_sha256':oracle.hashes,'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),
  'sources':{str(p.relative_to(ROOT)):sha(p) for p in (src/'finite_response.h',src/'response_math.h',src/'tools/finite_driver.cpp',src/'tools/finite_oracle.py',src/'tools/native_power_windows.py',Path(__file__),src/'tools/component_check.cjs')},
  'status':'pass' if len(checks)==4 and all(c['code']==0 for c in checks.values()) else 'fail'}
 budget.json(out/'finite-validation.json',report);print(json.dumps(report));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
