"""End-batch connected observer/band/candidate validation; no fitted inputs."""
import hashlib,itertools,json,os,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from ir_scene_oracle import IrSceneOracle
from observation_validate import corpus as observation_corpus
from validate import wsl
def corpus():
 for n,base in enumerate(itertools.islice(observation_corpus(),384)):
  f=bytearray(988);f[:348]=base[:348]
  for i in range(10):struct.pack_into('<f',f,4+i*4,(0.,.1,1.,20.)[(i+n)%4])
  struct.pack_into('<I',f,336,n%4);struct.pack_into('<I',f,344,n%5)
  for i in range(4):
   at=348+i*152;distance=(-100.,5.,100.,1000.,10000.,30000.)[(n+i)%6]
   struct.pack_into('<10f',f,at,20.+distance,2000.+(i-1.5)*(n%5),-30.+(i-1.5)*(n%7),0.,0.,0.,0.,0.,0.,1.)
   struct.pack_into('<6f',f,at+40,-4.,-2.,-1.,4.,2.,1.);struct.pack_into('<6f',f,at+64,-5.,-3.,-2.,5.,3.,2.)
   signal=(0.,1000.,30000.,1e7)[(n//5+i)%4]
   struct.pack_into('<13fIII',f,at+88,signal,0.,0.,0.,0.,0.,0.,0.,10.+i,20.+i,30.+i,0.,0.,1<<((n+i)%4),0,1000+i)
  struct.pack_into('<2IfI',f,956,n%3!=0,n%7==0,(.01,.1,.5)[(n//9)%3],0x3ff)
  f[972:974]=bytes((n%2,(n//2)%2));struct.pack_into('<IIf',f,976,(n//3)%2,17,.0003045864577870816)
  yield bytes(f)
def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);out=ROOT/'outputs/seeker-cm';src=ROOT/'fm-port/seeker-cm';tool=ref.parent/'tools';_,Budget=references(ref)
 plan=json.loads((out/'connected-mechanisms-plan.json').read_text());ledger=json.loads((out/'.benchmark-output.json').read_text())
 if ledger['total_limit']!=plan['ceiling_bytes']:raise ValueError('Wait for root to restore retained ceiling')
 budget=Budget(out,'ir-scene-validation',limits={'summary':plan['summary_per_run'],'diagnostic':plan['diagnostic_per_run'],'total':plan['ceiling_bytes']},reason=plan['purpose'])
 oracle=IrSceneOracle(ref,binary);fixtures=bytearray();answers=bytearray()
 try:
  for fixture in corpus():
   result=oracle.evaluate_scene(fixture);fixtures.extend(fixture);answers.extend(result)
   if len(fixtures)+len(answers)>500000:raise ValueError('Scene corpus ceiling')
 finally:
  if oracle.native_math:oracle.native_math.close()
 for name,data in [('ir-scene-fixtures.bin',fixtures),('ir-scene-expected.bin',answers)]:
  if not budget.write(out/name,lambda f,d=data:f.write(d),kind='diagnostic'):raise ValueError('Scene evidence missing')
 checks={};flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno']
 def run(label,args,env=None):
  p=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':p.returncode,'stdout':p.stdout[-6000:],'stderr':p.stderr[-4000:]};return p.returncode==0
 if run('native_build',['wsl.exe','--exec','g++',*flags,wsl(src/'tools/ir_scene_driver.cpp'),'-o',wsl(out/'ir-scene-native')]):run('native',['wsl.exe','--exec',wsl(out/'ir-scene-native'),wsl(out/'ir-scene-fixtures.bin'),wsl(out/'ir-scene-expected.bin')])
 lib=tool/'emsdk/upstream/emscripten/cache/sysroot/lib/wasm32-emscripten'
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/ir_scene_driver.cpp'),str(lib/'libc.a'),str(lib/'libcompiler_rt.a'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/'ir-scene.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),'ir-scene','988','220',str(tool/'live-browser/node_modules/playwright')],env)
 report={'cases':len(fixtures)//988,'checks':checks,'pilot_bytes':1208,'corpus_bytes':len(fixtures)+len(answers),'original_code_sha256':oracle.hashes,
  'scope':'Original full ordinary IR observer->band->candidate->finite response. Supplied immutable pose/signature/visibility services; complete query/signature requests and numerical callback order hashed. No Sun/world object in this corpus; Sun component is separately validated. Allocator calls and unused query padding excluded from digest.',
  'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),
  'sources':{str(p.relative_to(ROOT)):sha(p) for p in (src/'ir_scene.h',src/'optical_observation.h',src/'optical_candidate.h',src/'optical_band.h',src/'tools/ir_scene_driver.cpp',src/'tools/ir_scene_oracle.py',Path(__file__))},
  'status':'pass' if len(checks)==4 and all(v['code']==0 for v in checks.values()) else 'fail'}
 budget.json(out/'ir-scene-validation.json',report);print(json.dumps({'status':report['status'],'cases':report['cases'],'checks':checks}));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
