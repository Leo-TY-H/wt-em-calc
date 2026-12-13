"""End-batch current shell pose/bounds comparison. Root coordinates execution."""
import hashlib,json,math,os,random,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from ir_world_shell_oracle import IrShellOracle
from validate import wsl
def corpus():
 rng=random.Random(0x26106914141d250)
 quaternions=[(0.,0.,0.,1.),(0.,0.,0.,-1.),(0.,0.,0.,0.),(.6,0.,0.,.8),(-.6,0.,0.,-.8),(.1,.2,.3,.9)]
 edge=struct.unpack('<I',struct.pack('<f',.9998999834060669))[0]
 for delta in (-1,0,1):
  c=struct.unpack('<f',struct.pack('<I',edge+delta))[0];v=math.sqrt(1-c*c);quaternions.extend(((v,0.,0.,c),(v,0.,0.,-c)))
 for n in range(384):
  q0=quaternions[(n//2)%len(quaternions)];q1=quaternions[(n//(2*len(quaternions)))%len(quaternions)]
  old_time=(0.,10.,100.)[(n//3)%3];duration=(1.,1/48.,0.,1e-20,-.01)[(n//7)%5]
  fraction=(-.25,0.,.25,.5,.75,1.,1.25)[(n//5)%7]
  old=[rng.uniform(-3000,3000) for _ in range(3)]+list(q0)+[rng.uniform(-800,800) for _ in range(6)]+[old_time]
  new=[rng.uniform(-3000,3000) for _ in range(3)]+list(q1)+[rng.uniform(-800,800) for _ in range(6)]+[old_time+duration]
  yield struct.pack('<29fI2f',*old,*new,old_time+duration*fraction,n%2,(0.,.026,.05)[n%3],(-0.,.08,.2)[n%3])
def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);out=ROOT/'outputs/seeker-cm';src=ROOT/'fm-port/seeker-cm';tool=ref.parent/'tools';_,Budget=references(ref)
 plan=json.loads((out/'connected-mechanisms-plan.json').read_text());ledger=json.loads((out/'.benchmark-output.json').read_text())
 if ledger['total_limit']!=plan['ceiling_bytes']:raise ValueError('Root must restore the declared retained-work ceiling before the end batch')
 budget=Budget(out,'ir-world-shell-validation',limits={'summary':plan['summary_per_run'],'diagnostic':plan['diagnostic_per_run'],'total':plan['ceiling_bytes']},reason=plan['purpose'])
 oracle=IrShellOracle(ref,binary);fixtures=bytearray();answers=bytearray();sin_calls=status_calls=0
 try:
  for f in corpus():
   answer=oracle.evaluate_shell(f);fixtures.extend(f);answers.extend(answer);sin_calls+=oracle.sin_calls;status_calls+=oracle.status_calls
   if len(fixtures)+len(answers)>500000:raise ValueError('Declared shell corpus ceiling exceeded')
 finally:oracle.math.close()
 for name,data in [('ir-world-shell-fixtures.bin',fixtures),('ir-world-shell-expected.bin',answers)]:
  if not budget.write(out/name,lambda f,d=data:f.write(d),kind='diagnostic'):raise ValueError('Shell comparison evidence missing')
 flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno'];checks={}
 def run(label,args,env=None):
  result=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':result.returncode,'stdout':result.stdout[-6000:],'stderr':result.stderr[-4000:]};return result.returncode==0
 if run('native_build',['wsl.exe','--exec','g++',*flags,wsl(src/'tools/ir_world_shell_driver.cpp'),'-o',wsl(out/'ir-world-shell-native')]):run('native',['wsl.exe','--exec',wsl(out/'ir-world-shell-native'),wsl(out/'ir-world-shell-fixtures.bin'),wsl(out/'ir-world-shell-expected.bin')])
 lib=tool/'emsdk/upstream/emscripten/cache/sysroot/lib/wasm32-emscripten'
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/ir_world_shell_driver.cpp'),str(lib/'libc.a'),str(lib/'libcompiler_rt.a'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/'ir-world-shell.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),'ir-world-shell','128','104',str(tool/'live-browser/node_modules/playwright')],env)
 report={'cases':len(fixtures)//128,'checks':checks,'pilot_bytes':232,'corpus_bytes':len(fixtures)+len(answers),'sin_calls':sin_calls,'fp_status_calls':status_calls,
  'scope':'Current target-interface pose, position, zero bbox and extent bounds. Actual original acos and SSE/AVX sine; bounded finite scalar domain. Scene scheduling/history production and FP exception-status certification remain separate.',
  'original_code_sha256':oracle.hashes,'scalar_code_sha256':oracle.math.scalar_hashes,'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),
  'sources':{str(p.relative_to(ROOT)):sha(p) for p in (src/'ir_world_shell_pose.h',src/'release_math.h',src/'response_math.h',src/'tools/ir_world_shell_driver.cpp',src/'tools/ir_world_shell_oracle.py',Path(__file__))},
  'status':'pass' if len(checks)==4 and all(r['code']==0 for r in checks.values()) else 'fail'}
 budget.json(out/'ir-world-shell-validation.json',report);print(json.dumps({'status':report['status'],'cases':report['cases'],'checks':checks}));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
