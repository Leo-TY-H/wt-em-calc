"""End-batch current aircraft pose ring/precision comparison."""
import hashlib,json,os,random,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from ir_world_aircraft_pose_oracle import IrAircraftPoseOracle
from validate import wsl
def corpus():
 rng=random.Random(0x261069140e4b220);quaternions=((0.,0.,0.,1.),(0.,0.,0.,-1.),(.6,0.,0.,.8),(-.6,0.,0.,-.8),(.1,.2,.3,.9),(0.,0.,0.,0.))
 for n in range(384):
  f=bytearray(280);first=n%4;count=(n//4)%4+1;step=(1/48.,1.,0.,1e-20)[(n//16)%4];base=(0.,10.,100000.)[(n//64)%3]
  for logical in range(4):
   i=(first+logical)%4;q=quaternions[(logical+n//3)%len(quaternions)]
   position=[rng.uniform(-100000,100000)+rng.uniform(-1e-5,1e-5) for _ in range(3)];velocity=[rng.uniform(-500,500) for _ in range(3)]
   struct.pack_into('<4d7fI',f,i*64,base+logical*step,*position,*velocity,*q,0xdeadbeef)
  fraction=(-.5,0.,.5,1.,1.5)[(n//7)%5];query=base+(count-1)*step*fraction
  struct.pack_into('<4IfI',f,256,first,(first+count)%4,count,4,query,n%2);yield bytes(f)
def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);out=ROOT/'outputs/seeker-cm';src=ROOT/'fm-port/seeker-cm';tool=ref.parent/'tools';_,Budget=references(ref)
 plan=json.loads((out/'connected-mechanisms-plan.json').read_text());ledger=json.loads((out/'.benchmark-output.json').read_text())
 if ledger['total_limit']!=plan['ceiling_bytes']:raise ValueError('Wait for root to restore retained ceiling')
 budget=Budget(out,'ir-world-aircraft-pose-validation',limits={'summary':plan['summary_per_run'],'diagnostic':plan['diagnostic_per_run'],'total':plan['ceiling_bytes']},reason=plan['purpose'])
 oracle=IrAircraftPoseOracle(ref,binary);fixtures=bytearray();answers=bytearray();sine=status=0
 try:
  for fixture in corpus():
   result=oracle.evaluate_aircraft_pose(fixture);fixtures.extend(fixture);answers.extend(result);sine+=oracle.sin_calls;status+=oracle.status_calls
   if len(fixtures)+len(answers)>500000:raise ValueError('Aircraft pose corpus ceiling')
 finally:oracle.math.close()
 prefix='ir-world-aircraft-pose'
 for suffix,data in [('fixtures.bin',fixtures),('expected.bin',answers)]:
  if not budget.write(out/(prefix+'-'+suffix),lambda f,d=data:f.write(d),kind='diagnostic'):raise ValueError('Aircraft pose evidence missing')
 checks={};flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno']
 def run(label,args,env=None):
  p=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':p.returncode,'stdout':p.stdout[-6000:],'stderr':p.stderr[-4000:]};return p.returncode==0
 if run('native_build',['wsl.exe','--exec','g++',*flags,wsl(src/'tools/ir_world_aircraft_pose_driver.cpp'),'-o',wsl(out/(prefix+'-native'))]):run('native',['wsl.exe','--exec',wsl(out/(prefix+'-native')),wsl(out/(prefix+'-fixtures.bin')),wsl(out/(prefix+'-expected.bin'))])
 lib=tool/'emsdk/upstream/emscripten/cache/sysroot/lib/wasm32-emscripten'
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/ir_world_aircraft_pose_driver.cpp'),str(lib/'libc.a'),str(lib/'libcompiler_rt.a'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/(prefix+'.wasm'))]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),prefix,'280','96',str(tool/'live-browser/node_modules/playwright')],env)
 report={'cases':len(fixtures)//280,'checks':checks,'pilot_bytes':376,'corpus_bytes':len(fixtures)+len(answers),'original_code_sha256':oracle.hashes,'sine_calls':sine,'fp_status_calls':status,
  'scope':'Full current aircraft history sampler140e4b220 and wrapper140fce150, counts1..4 with wrap/extrapolation, original acos and SSE/AVX sine. No-history matrix conversion and history publication remain separate bindings.',
  'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),
  'sources':{str(p.relative_to(ROOT)):sha(p) for p in (src/'ir_world_aircraft_pose.h',src/'ir_world_shell_pose.h',src/'tools/ir_world_aircraft_pose_driver.cpp',src/'tools/ir_world_aircraft_pose_oracle.py',Path(__file__))},
  'status':'pass' if len(checks)==4 and all(v['code']==0 for v in checks.values()) else 'fail'}
 budget.json(out/(prefix+'-validation.json'),report);print(json.dumps({'status':report['status'],'cases':report['cases'],'checks':checks}));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
