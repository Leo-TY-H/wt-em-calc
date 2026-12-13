"""Grouped end-batch validation for shared current designation helpers."""
import hashlib,json,os,random,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from ir_world_designation_oracle import IrWorldDesignationOracle
from validate import wsl
def corpus():
 rng=random.Random(0x261069143666960)
 for n in range(384):
  f=bytearray(616);q=((0.,0.,0.,1.),(.1,.2,.3,.9),(0.,0.,0.,0.))[(n//7)%3]
  struct.pack_into('<14f',f,0,10.,2000.,30.,*q,500.,2.,1.,0.,0.,0.,10.)
  for j in range(4):
   o=56+j*80;struct.pack_into('<I',f,o,j);f[o+2]=(n+j)%3;struct.pack_into('<3f',f,o+4,20.,2100.,40.);f[o+0x10]=(n+j)%3
   struct.pack_into('<7f',f,o+0x14,10.+(-2.,-.1,0.,.1,2.)[(n+j)%5],1000.,2000.,200.,1.,.1,.2);f[o+0x30]=(n+j)%2
   struct.pack_into('<3f',f,o+0x34,*[rng.uniform(-20,20) for _ in range(3)]);f[o+0x48]=(n+j)%2;f[o+0x49]=(n+j)%3;f[o+0x4a]=j;struct.pack_into('<I',f,o+0x4c,100+j)
  struct.pack_into('<3If',f,376,n%5,(0,1,2,15)[n%4],(0,4,8,15)[(n//3)%4],(0.,.1,1.)[n%3]);f[392:528]=bytes((i+n*3)&255 for i in range(136))
  values=[10.,2000.,30.,500.,2.,1.,1.,(0.,1e-20,.1)[n%3],.2,.01,.02,.03,5000.,2100.,200.,400.,4.,2.]
  struct.pack_into('<18fI2fI',f,528,*values,n%8,(0.,10.,1000.)[(n//5)%3],-20.,n%4)
  yield bytes(f)
def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);out=ROOT/'outputs/seeker-cm';src=ROOT/'fm-port/seeker-cm';tool=ref.parent/'tools';_,Budget=references(ref)
 plan=json.loads((out/'connected-mechanisms-plan.json').read_text());ledger=json.loads((out/'.benchmark-output.json').read_text())
 if ledger['total_limit']!=plan['ceiling_bytes']:raise ValueError('Wait for root to restore retained ceiling')
 budget=Budget(out,'ir-world-designation-validation',limits={'summary':plan['summary_per_run'],'diagnostic':plan['diagnostic_per_run'],'total':plan['ceiling_bytes']},reason=plan['purpose'])
 oracle=IrWorldDesignationOracle(ref,binary);fixtures=bytearray();answers=bytearray()
 for fixture in corpus():
  result=oracle.evaluate_designation(fixture);fixtures.extend(fixture);answers.extend(result)
  if len(fixtures)+len(answers)>500000:raise ValueError('Designation corpus ceiling')
 for name,data in [('ir-world-designation-fixtures.bin',fixtures),('ir-world-designation-expected.bin',answers)]:
  if not budget.write(out/name,lambda f,d=data:f.write(d),kind='diagnostic'):raise ValueError('Designation evidence missing')
 checks={};flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno']
 def run(label,args,env=None):
  p=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':p.returncode,'stdout':p.stdout[-6000:],'stderr':p.stderr[-4000:]};return p.returncode==0
 if run('native_build',['wsl.exe','--exec','g++',*flags,wsl(src/'tools/ir_world_designation_driver.cpp'),'-o',wsl(out/'ir-world-designation-native')]):run('native',['wsl.exe','--exec',wsl(out/'ir-world-designation-native'),wsl(out/'ir-world-designation-fixtures.bin'),wsl(out/'ir-world-designation-expected.bin')])
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/ir_world_designation_driver.cpp'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/'ir-world-designation.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),'ir-world-designation','616','140',str(tool/'live-browser/node_modules/playwright')],env)
 report={'cases':len(fixtures)//616,'checks':checks,'pilot_bytes':756,'corpus_bytes':len(fixtures)+len(answers),'original_code_sha256':oracle.hashes,
  'scope':'Full shared row selection and92-byte producer143666d20/143666960 plus INS designation14550b1f0. Supplied actual-shape records, current body and explicit lag limit. No record-provider production or parent launch certification.',
  'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),
  'sources':{str(p.relative_to(ROOT)):sha(p) for p in (src/'ir_world_designation.h',src/'tools/ir_world_designation_driver.cpp',src/'tools/ir_world_designation_oracle.py',Path(__file__))},
  'status':'pass' if len(checks)==4 and all(v['code']==0 for v in checks.values()) else 'fail'}
 budget.json(out/'ir-world-designation-validation.json',report);print(json.dumps({'status':report['status'],'cases':report['cases'],'checks':checks}));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
