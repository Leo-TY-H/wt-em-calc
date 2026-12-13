"""End-batch exact common guided/CM aircraft release gate and getter ordering."""
import hashlib,json,os,random,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from ir_manager_release_oracle import IrReleaseOracle
from validate import wsl
def corpus():
 rng=random.Random(0x26106914148c230)
 for n in range(512):
  f=bytearray(160);f[0]=int(n%5!=0);f[1]=(n//5)%2;f[3]=255 if n%3==0 else n%8;struct.pack_into('<I',f,4,(7,8,9,14)[n%4])
  unlimited=2147440000.;pairs=((-unlimited,unlimited),(0.,1.),(.2,.8),(.8,1.),(0.,0.))
  struct.pack_into('<2f',f,8,(unlimited,5.,10.,0.)[n%4],(unlimited,5.,10.,0.)[(n//4)%4]);struct.pack_into('<6f',f,16,*pairs[n%5],*pairs[(n//5)%5],*((-unlimited,unlimited),(0.,300.),(300.,500.),(500.,1000.))[(n//25)%4])
  fractions=(-.1,0.,.2,.5,.8,1.,1.1,float('nan'));struct.pack_into('<4f',f,40,fractions[n%8],fractions[(n//8)%8],(0.,5.,10.,20.)[(n//16)%4],(-500.,0.,1000.,18300.,30000.)[n%5]);struct.pack_into('<4d',f,56,(0.,5.,10.,20.)[(n//32)%4],rng.uniform(-800.,800.),rng.uniform(-80.,80.),rng.uniform(-80.,80.));struct.pack_into('<3f',f,88,18300.,1.225000023841858,1.225000023841858)
  struct.pack_into('<IiQ',f,120,(12,13)[n%2],n%5,((n//3)%8)<<28)
  for j in range(4):f[136+j]=int((n+j)%7==0)
  for j in range(7):f[140+j]=(n//(j+1))%3
  yield bytes(f)
def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);out=ROOT/'outputs/seeker-cm';src=ROOT/'fm-port/seeker-cm';tool=ref.parent/'tools';_,Budget=references(ref)
 plan=json.loads((out/'connected-mechanisms-plan.json').read_text());ledger=json.loads((out/'.benchmark-output.json').read_text())
 if ledger['total_limit']!=plan['ceiling_bytes']:raise ValueError('Wait for root to restore retained ceiling')
 budget=Budget(out,'ir-manager-release-validation',limits={'summary':plan['summary_per_run'],'diagnostic':plan['diagnostic_per_run'],'total':plan['ceiling_bytes']},reason=plan['purpose']);oracle=IrReleaseOracle(ref,binary);fixtures=bytearray();answers=bytearray()
 for fixture in corpus():
  answers.extend(oracle.evaluate(fixture));fixtures.extend(fixture)
  if len(fixtures)+len(answers)>1000000:raise ValueError('Release corpus ceiling')
 prefix='ir-manager-release'
 for suffix,data in [('fixtures.bin',fixtures),('expected.bin',answers)]:
  if not budget.write(out/(prefix+'-'+suffix),lambda f,d=data:f.write(d),kind='diagnostic'):raise ValueError('Release evidence missing')
 checks={};flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno']
 def run(label,args,env=None):
  p=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':p.returncode,'stdout':p.stdout[-6000:],'stderr':p.stderr[-4000:]};return p.returncode==0
 if run('native_build',['wsl.exe','--exec','g++',*flags,wsl(src/'tools/ir_manager_release_driver.cpp'),'-o',wsl(out/(prefix+'-native'))]):run('native',['wsl.exe','--exec',wsl(out/(prefix+'-native')),wsl(out/(prefix+'-fixtures.bin')),wsl(out/(prefix+'-expected.bin'))])
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/ir_manager_release_driver.cpp'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/(prefix+'.wasm'))]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),prefix,'160','16',str(tool/'live-browser/node_modules/playwright')],env)
 report={'cases':len(fixtures)//160,'checks':checks,'pilot_bytes':176,'corpus_bytes':len(fixtures)+len(answers),'original_code_sha256':oracle.hashes,
  'scope':'Original shared release blocks, actual14147f7b0 getter choreography and140e031c0(false) gear helper. Selected gun andcomponent virtual results are explicit services; FNV trace compares everyreached call andarguments. Numerical FMfields/atmosphere are supplied fixtures. Does not claim reconstruction of selected-gun14147f230 itself.',
  'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),
  'sources':{str(p.relative_to(ROOT)):sha(p) for p in (src/'ir_manager_release_limits.h',src/'tools/ir_manager_release_driver.cpp',src/'tools/ir_manager_release_oracle.py',Path(__file__))},
  'status':'pass' if len(checks)==4 and all(v['code']==0 for v in checks.values()) else 'fail'}
 budget.json(out/(prefix+'-validation.json'),report);print(json.dumps({'status':report['status'],'cases':report['cases'],'checks':checks}));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
