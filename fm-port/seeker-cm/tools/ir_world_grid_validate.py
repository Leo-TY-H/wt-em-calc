"""Grouped end-batch validation of current ordered source-grid traversal."""
import hashlib,json,math,os,random,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from ir_world_grid_oracle import IrWorldGridOracle
from validate import wsl
def corpus():
 rng=random.Random(0x2610691405fb4f0)
 for case in range(384):
  f=bytearray(672);origin=[rng.uniform(-70000,70000) for _ in range(3)]
  axis=[rng.uniform(-1,1) for _ in range(3)];norm=math.sqrt(sum(v*v for v in axis));axis=[v/norm for v in axis]
  if case%17==0:axis=[0.,0.,0.]
  cosine=(-1.,0.,.2,.7,.9998477101325989,1.)[case%6];minimum=(-100.,0.,50.,500.)[(case//3)%4];maximum=(0.,100.,1000.,30000.,100000.)[(case//5)%5]
  struct.pack_into('<10f',f,0,*origin,*axis,cosine,minimum,maximum,10.)
  struct.pack_into('<3I',f,40,(2,3,4,5,6,7)[case%6],0xffffffff,(0xfe,0x60,0x80,0x22,0x1c,0x42)[(case//7)%6])
  f[52:57]=bytes((case%2,1,1,case%2,(case//3)%2));struct.pack_into('<f',f,60,(0.,.01,25.,10000.)[(case//11)%4])
  prefix=case%5;struct.pack_into('<I',f,64,prefix)
  for i in range(prefix):struct.pack_into('<I',f,68+4*i,i+1)
  struct.pack_into('<IfI',f,84,0,0.,12)
  for i in range(12):
   at=96+i*48;g=(i+case)%3;radius=(0.,.1,10.,50.,100.,1000.)[(i+case//5)%6]
   distance=(0.,49.999,50.,100.,1000.,30000.)[(i+case//9)%6]
   position=[origin[j]+axis[j]*distance+rng.uniform(-100,100) for j in range(3)]
   if i%4==0:position=[origin[j]+axis[j]*distance for j in range(3)]
   if case%13==0:position[0]=(case%2*2-1)*2048.+(-.001,0.,.001)[i%3];position[2]=position[0]
   struct.pack_into('<4f',f,at,*position,radius)
   kind=(2,3,4)[i%3] if g==2 else (0,5,13)[i%3]
   activity=0 if (i+case)%19==0 else 1;flags90=0x4 if (i+case)%23==0 else 0
   flags94=0x8001 if g==0 else (0,0x18020)[i%2]
   struct.pack_into('<8I',f,at+16,i+1,g,kind,activity,flags90,flags94,(i+case)%4,case%2)
  yield bytes(f)
def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);out=ROOT/'outputs/seeker-cm';src=ROOT/'fm-port/seeker-cm';tool=ref.parent/'tools';_,Budget=references(ref)
 plan=json.loads((out/'connected-mechanisms-plan.json').read_text());ledger=json.loads((out/'.benchmark-output.json').read_text())
 if ledger['total_limit']!=plan['ceiling_bytes']:raise ValueError('Wait for root to restore retained ceiling')
 budget=Budget(out,'ir-world-grid-validation',limits={'summary':plan['summary_per_run'],'diagnostic':plan['diagnostic_per_run'],'total':plan['ceiling_bytes']},reason=plan['purpose'])
 oracle=IrWorldGridOracle(ref,binary);fixtures=bytearray();answers=bytearray()
 for fixture in corpus():
  answer=oracle.evaluate_grid(fixture);fixtures.extend(fixture);answers.extend(answer)
  if len(fixtures)+len(answers)>500000:raise ValueError('Grid corpus ceiling')
 for name,data in [('ir-world-grid-fixtures.bin',fixtures),('ir-world-grid-expected.bin',answers)]:
  if not budget.write(out/name,lambda f,d=data:f.write(d),kind='diagnostic'):raise ValueError('Grid evidence missing')
 checks={};flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno']
 def run(label,args,env=None):
  p=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':p.returncode,'stdout':p.stdout[-6000:],'stderr':p.stderr[-4000:]};return p.returncode==0
 if run('native_build',['wsl.exe','--exec','g++',*flags,wsl(src/'tools/ir_world_grid_driver.cpp'),'-o',wsl(out/'ir-world-grid-native')]):run('native',['wsl.exe','--exec',wsl(out/'ir-world-grid-native'),wsl(out/'ir-world-grid-fixtures.bin'),wsl(out/'ir-world-grid-expected.bin')])
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/ir_world_grid_driver.cpp'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/'ir-world-grid.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),'ir-world-grid','672','72',str(tool/'live-browser/node_modules/playwright')],env)
 report={'cases':len(fixtures)//672,'checks':checks,'pilot_bytes':744,'corpus_bytes':len(fixtures)+len(answers),'original_code_sha256':oracle.hashes,
  'scope':'Original1405fb4f0 geometry/order and1405fe590 eligibility, supplied registry with absent observer, actual grid-node snapshots and virtual lifetime/getter results. This does not certify terrain visibility, cached-list production or a full engagement.',
  'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),
  'sources':{str(p.relative_to(ROOT)):sha(p) for p in (src/'ir_world_grid.h',src/'ir_world_sources.h',src/'cm_lifecycle_grid.h',src/'tools/ir_world_grid_driver.cpp',src/'tools/ir_world_grid_oracle.py',Path(__file__))},
  'status':'pass' if len(checks)==4 and all(v['code']==0 for v in checks.values()) else 'fail'}
 budget.json(out/'ir-world-grid-validation.json',report);print(json.dumps({'status':report['status'],'cases':report['cases'],'checks':checks}));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
