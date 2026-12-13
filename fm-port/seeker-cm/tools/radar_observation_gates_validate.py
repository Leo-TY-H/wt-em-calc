"""Current radar gates original-instruction checks; root's grouped batch only."""
import hashlib,json,os,random,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from radar_observation_gates_oracle import RadarGateOracle
from validate import wsl
def corpus():
 rng=random.Random(0x26106914413d810)
 for n in range(768):
  f=bytearray(256);kind=n//384
  for axis in range(2):
   at=axis*36;f[at]=(n>>(axis+1))%3
   minimum,period,maximum=(-1000.,20000.,19000.) if axis==0 else (-2000.,4000.,2000.)
   struct.pack_into('<8f',f,at+4,minimum,period,maximum,1.,(0.,1.,50.,500.,30000.)[(n+axis)%5],(10.,100.,1000.)[(n//5+axis)%3],(0.,.001,.2,.8,.999,1.)[(n//15+axis)%6],(0.,.05,.2)[(n//90+axis)%3])
  f[72]=(n//2)%3;f[73]=(n//6)%3
  struct.pack_into('<5f',f,76,(0.,10.,100.)[(n//18)%3],(0.,20.,200.)[(n//54)%3],.1,(0.,.2)[n%2],(0.,.1)[(n//3)%2]);f[96]=(n//2)%2;struct.pack_into('<2f',f,100,.01,100.)
  for axis in range(2):
   start=rng.uniform(-25000,25000) if not axis else rng.uniform(-4000,4000);end=start+rng.uniform(-100.,100.)
   struct.pack_into('<6f',f,108+axis*24,start,end,rng.choice([0.,.1,1.,100.,4000.,30000.]),rng.choice([start,end,0.]),rng.choice([0.,100.,1000.]),rng.choice([0.,10.,10000.]))
  struct.pack_into('<10f',f,156,*[rng.uniform(-.1,.1) for _ in range(4)],rng.choice([0.,.01,.1,.3]),rng.choice([0.,.01,.1,.3]),.2,.2,rng.choice([-100.,0.,50.]),rng.choice([-.5,0.,.1,.5]));f[196]=(n//4)%2
  struct.pack_into('<I4fI4f',f,200,kind,-100.,-20.,20.,100.,n%3,12.,-13.,14.,-15.);yield bytes(f)
def main():
 ref,binary=map(Path,sys.argv[1:3]);out=ROOT/'outputs/seeker-cm';src=ROOT/'fm-port/seeker-cm';tool=ref.parent/'tools';_,Budget=references(ref)
 plan=json.loads((out/'connected-mechanisms-plan.json').read_text());ledger=json.loads((out/'.benchmark-output.json').read_text())
 if ledger['total_limit']!=plan['ceiling_bytes']:raise ValueError('Wait for retained workstream ceiling')
 budget=Budget(out,'radar-gates-validation',limits={'summary':1000000,'diagnostic':25000000,'total':plan['ceiling_bytes']},reason=plan['purpose']);oracle=RadarGateOracle(ref,binary);fixtures=bytearray();answers=bytearray()
 for f in corpus():
  answer=oracle.evaluate_gate(f);fixtures.extend(f);answers.extend(answer)
  if len(fixtures)+len(answers)>250000:raise ValueError('Radar gates corpus ceiling')
 for name,data in [('radar-gates-fixtures.bin',fixtures),('radar-gates-expected.bin',answers)]:
  if not budget.write(out/name,lambda stream,d=data:stream.write(d),kind='diagnostic'):raise ValueError('Radar gate evidence not retained')
 checks={};flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno']
 def run(label,args,env=None):
  r=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':r.returncode,'stdout':r.stdout[-6000:],'stderr':r.stderr[-4000:]};return r.returncode==0
 driver=src/'tools/radar_observation_gates_driver.cpp'
 if run('native_build',['wsl.exe','--exec','g++',*flags,wsl(driver),'-o',wsl(out/'radar-gates-native')]):run('native',['wsl.exe','--exec',wsl(out/'radar-gates-native'),wsl(out/'radar-gates-fixtures.bin'),wsl(out/'radar-gates-expected.bin')])
 lib=tool/'emsdk/upstream/emscripten/cache/sysroot/lib/wasm32-emscripten'
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(driver),str(lib/'libc.a'),str(lib/'libcompiler_rt.a'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/'radar-gates.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),'radar-gates','256','20',str(tool/'live-browser/node_modules/playwright')],env)
 report={'status':'pass' if len(checks)==4 and all(v['code']==0 for v in checks.values()) else 'fail','cases':len(fixtures)//256,'checks':checks,'pilot_bytes':276,'corpus_bytes':len(fixtures)+len(answers),'original_code_sha256':oracle.hashes,'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),'scope':'Complete current scalar and combined gates, notch overlap, ambiguity, reference response, preserved rejection output. Profiling disabled. Finite ordinary inputs; no scene service substitution.','sources':{str(p.relative_to(ROOT)):sha(p) for p in (src/'radar_observation_gates.h',src/'radar_support_math.h',driver,src/'tools/radar_observation_gates_oracle.py',Path(__file__))}}
 budget.json(out/'radar-gates-validation.json',report);print(json.dumps({'status':report['status'],'cases':report['cases'],'checks':checks}));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
