"""Prepared original fixed-step/history scheduler comparison; root batch only."""
import hashlib,json,os,random,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from cm_motion_catchup_oracle import CmMotionCatchupOracle
from validate import wsl
def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);out=ROOT/'outputs/seeker-cm';src=ROOT/'fm-port/seeker-cm';tool=ref.parent/'tools';_,Budget=references(ref)
 plan=json.loads((out/'connected-mechanisms-plan.json').read_text());ceiling=plan['ceiling_bytes'];ledger=json.loads((out/'.benchmark-output.json').read_text())
 if ceiling!=150000000 or ledger['total_limit']!=ceiling:raise ValueError('Root connected-mechanisms budget must be active')
 budget=Budget(out,'cm-catchup-validation',limits={'summary':1000000,'diagnostic':25000000,'total':ceiling},reason=plan['purpose']);oracle=CmMotionCatchupOracle(ref,binary);fixtures=bytearray();answers=bytearray();rng=random.Random(0x2610691414242e0)
 for n in range(256):
  f=bytearray(288);struct.pack_into('<2fiIf2I',f,0,(-1.,0.,.01,.02083333395421505,.045,.5,1.,3.)[n%8],(0.,.02083333395421505,.04,-.02)[(n//8)%4],(-1,0,1,2,8,32)[(n//5)%6],n%32,(2999.99,3000.,-3000.,float('inf'),float('nan'))[(n//32)%5],0,3 if n%7==0 else 0)
  for at in (40,164):
   f[at:at+124]=rng.randbytes(124);struct.pack_into('<14f',f,at,*([rng.uniform(-100,100) for _ in range(3)]+[0.,0.,0.,1.]+[10.,0.,0.]+[0.,0.,0.]+[0.]))
  if n%11==0:struct.pack_into('<f',f,40,(1000000.,-1000000.,float('nan'))[(n//11)%3])
  result=oracle.evaluate(bytes(f));fixtures.extend(f);answers.extend(result)
  if n==0 and (len(f)+len(result))*768>1000000:raise ValueError('Catchup corpus estimate exceeds compact ceiling')
 for n in range(256):
  f=bytearray(288);duration=(0.,-.02,.00009999999747378752,.02083333395421505,.5,1.)[n%6];elapsed=(-.1,0.,.01,.04,2.)[(n//6)%5]
  struct.pack_into('<2f',f,0,elapsed,duration);struct.pack_into('<I',f,28,1)
  old=[rng.uniform(-100,100) for _ in range(3)];velocity=[rng.uniform(-20,20) for _ in range(3)]
  current=[old[j]+velocity[j]*duration+rng.uniform(-.03,.03) for j in range(3)] if n%3 else [rng.uniform(-100,100) for _ in range(3)]
  current_velocity=[v*(1 if n%4 else -1) for v in velocity]
  for at,values in ((40,old),(68,velocity),(164,current),(192,current_velocity)):struct.pack_into('<3f',f,at,*values)
  result=oracle.evaluate(bytes(f));fixtures.extend(f);answers.extend(result)
 for n in range(256):
  f=bytearray(288);struct.pack_into('<f',f,0,(-1.,0.,.1,.5,1.,2.)[n%6]);struct.pack_into('<II',f,28,2,n%2)
  quaternions=[(0.,0.,0.,1.),(0.,0.,0.,-1.),(0.,0.,0.,.5),(.5,.5,.5,.5),(-.5,.5,-.5,-.5)]
  for j,at in enumerate((40,164)):
   f[at:at+124]=rng.randbytes(124)
   for offset in list(range(0,56,4))+list(range(64,80,4))+[84,88,104]:struct.pack_into('<f',f,at+offset,rng.uniform(-100,100))
   q=quaternions[(n//2+j)%len(quaternions)]
   if n>=160:
    q=[rng.uniform(-1,1) for _ in range(4)];norm=sum(v*v for v in q)**.5;q=[v/norm for v in q]
   struct.pack_into('<4f',f,at+12,*q)
  result=oracle.evaluate(bytes(f));fixtures.extend(f);answers.extend(result)
 if oracle.math:oracle.math.close()
 for name,data in [('cm-motion-catchup-fixtures.bin',fixtures),('cm-motion-catchup-expected.bin',answers)]:
  if not budget.write(out/name,lambda f,d=data:f.write(d),kind='diagnostic'):raise ValueError('Catchup evidence incomplete')
 checks={};flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno']
 def run(label,args,env=None):
  r=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':r.returncode,'stdout':r.stdout[-6000:],'stderr':r.stderr[-4000:]};return r.returncode==0
 if run('native_build',['wsl.exe','--exec','g++',*flags,wsl(src/'tools/cm_motion_catchup_driver.cpp'),'-o',wsl(out/'cm-motion-catchup-native')]):run('native',['wsl.exe','--exec',wsl(out/'cm-motion-catchup-native'),wsl(out/'cm-motion-catchup-fixtures.bin'),wsl(out/'cm-motion-catchup-expected.bin')])
 lib=tool/'emsdk/upstream/emscripten/cache/sysroot/lib/wasm32-emscripten'
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/cm_motion_catchup_driver.cpp'),str(lib/'libc.a'),str(lib/'libcompiler_rt.a'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/'cm-motion-catchup.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),'cm-motion-catchup','288','288',str(tool/'live-browser/node_modules/playwright')],env)
 names=['cm_motion_catchup.h','cm_motion_visual.h','cm_motion_interpolation.h','cm_motion.h','ir_world_shell_pose.h','tools/cm_motion_catchup_driver.cpp','tools/cm_motion_catchup_oracle.py','tools/cm_motion_catchup_validate.py']
 report={'status':'pass' if len(checks)==4 and all(r['code']==0 for r in checks.values()) else 'fail','cases':768,'case_types':{'scheduler':256,'visual_position':256,'body_interpolation':256},'pilot_bytes':576,'corpus_bytes':len(fixtures)+len(answers),'checks':checks,'original_code_sha256':oracle.hashes,'scalar_code_sha256':oracle.math.scalar_hashes if oracle.math else {},'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),'sources':{str((src/name).relative_to(ROOT)):sha(src/name) for name in names},'scope':'Full1414242e0 original scheduler, including complete124-byte history copies, warning clamp, default/physics step, preincrement iteration limit, false-motion time advance, coordinate/velocity/NaN gates, final child time arguments and observable property/motion/visual callback order. Supplied motion callback is a test service, not a physical substitute. Complete141424910 visual-position helper covers quadratic/linear paths and extrapolation. Complete143459340 body interpolation includes preserved destination bytes and actual scalar math. Outer141424600 visual wrapper is not covered.'}
 budget.json(out/'cm-motion-catchup-validation.json',report);print(json.dumps({'status':report['status'],'cases':768,'checks':checks}));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
