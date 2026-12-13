"""Prepared current original-instruction shell-grid mutation suite; root batch only."""
import hashlib,json,os,random,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from cm_lifecycle_grid_oracle import CmLifecycleGridOracle
from validate import wsl
def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);out=ROOT/'outputs/seeker-cm';src=ROOT/'fm-port/seeker-cm';tool=ref.parent/'tools';_,Budget=references(ref)
 plan=json.loads((out/'connected-mechanisms-plan.json').read_text());ceiling=plan['ceiling_bytes'];ledger=json.loads((out/'.benchmark-output.json').read_text())
 if ceiling!=150000000 or ledger['total_limit']!=ceiling:raise ValueError('Root 150 MB connected-mechanisms budget must be active')
 budget=Budget(out,'cm-grid-validation',limits={'summary':1000000,'diagnostic':25000000,'total':ceiling},reason=plan['purpose']);oracle=CmLifecycleGridOracle(ref,binary)
 fixtures=bytearray();answers=bytearray();rng=random.Random(0x2610691405f11b0);counts={'bind':0,'unbind':0,'compact':0};checks={}
 for n in range(64):
  f=bytearray(1032);commands=[]
  def append(op,actor,g,xyz,radius):commands.append(struct.pack('<III4fI',op,actor,g,*xyz,radius,1));counts[('bind','unbind','compact')[op]]+=1
  for a in range(16):
   xyz=(rng.choice([-32768.,-2048.001,-2048.,-.001,0.,2047.999,2048.,32768.]),rng.uniform(-100,100),rng.choice([-2048.,0.,2048.,32768.]))
   append(0,a,(a+n)%2 if n%3==0 else 0,xyz,rng.choice([0.,.25,1.,3.,-0.]))
  for a in range(8):append(1,(a*2+n)%16,0,(0.,0.,0.),0.)
  # Free-list reuse, transfer to another grid, unmasked-coarse changes and
  # cell-order compaction occur in different orders across the same suite.
  if n%2:append(2,0,0,(0.,0.,0.),0.)
  for a in range(4):append(0,(a*2+n)%16,n%2,(32768.*(a%2),0.,2048.*a),float(a+1))
  append(2,0,0,(0.,0.,0.),0.);append(2,0,1,(0.,0.,0.),0.)
  struct.pack_into('<II',f,0,len(commands),n%2)
  for i,c in enumerate(commands):f[8+i*32:40+i*32]=c
  # Pilot is the first full representative calculation; all later cases use
  # the same fixed-size format and bounded original-instruction counter.
  result=oracle.evaluate(bytes(f));fixtures.extend(f);answers.extend(result)
  if n==0 and (len(f)+len(result))*64>1000000:raise ValueError('Grid corpus estimate exceeds declared compact ceiling')
 for name,data in [('cm-lifecycle-grid-fixtures.bin',fixtures),('cm-lifecycle-grid-expected.bin',answers)]:
  if not budget.write(out/name,lambda f,d=data:f.write(d),kind='diagnostic'):raise ValueError('Grid evidence incomplete')
 flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno']
 def run(label,args,env=None):
  r=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':r.returncode,'stdout':r.stdout[-6000:],'stderr':r.stderr[-4000:]};return r.returncode==0
 if run('native_build',['wsl.exe','--exec','g++',*flags,wsl(src/'tools/cm_lifecycle_grid_driver.cpp'),'-o',wsl(out/'cm-lifecycle-grid-native')]):run('native',['wsl.exe','--exec',wsl(out/'cm-lifecycle-grid-native'),wsl(out/'cm-lifecycle-grid-fixtures.bin'),wsl(out/'cm-lifecycle-grid-expected.bin')])
 lib=tool/'emsdk/upstream/emscripten/cache/sysroot/lib/wasm32-emscripten'
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/cm_lifecycle_grid_driver.cpp'),str(lib/'libc.a'),str(lib/'libcompiler_rt.a'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/'cm-lifecycle-grid.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),'cm-lifecycle-grid','1032','8368',str(tool/'live-browser/node_modules/playwright')],env)
 names=['cm_lifecycle_grid.h','tools/cm_lifecycle_grid_driver.cpp','tools/cm_lifecycle_grid_oracle.py','tools/cm_lifecycle_grid_validate.py']
 report={'status':'pass' if len(checks)==4 and all(r['code']==0 for r in checks.values()) else 'fail','cases':64,'commands':counts,'pilot_bytes':9400,'corpus_bytes':len(fixtures)+len(answers),'checks':checks,'original_code_sha256':oracle.hashes,'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),'sources':{str((src/name).relative_to(ROOT)):sha(src/name) for name in names},'scope':'Original full bind and compaction with actual insertion/unlink children. Supplied bounded allocator storage, successful/failed optional shrinking. Complete logical cells, live/sentinel nodes and actor bindings. Maintenance threshold, periodic ECS update and reset not yet covered by this suite.'}
 budget.json(out/'cm-lifecycle-grid-validation.json',report);print(json.dumps({'status':report['status'],'cases':64,'checks':checks}));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
