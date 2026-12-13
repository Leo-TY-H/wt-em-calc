"""Grouped end-batch full launch reset, jitter and shared-seed verification."""
import hashlib,itertools,json,os,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from ir_manager_launch_oracle import IrLaunchOracle
from random_validate import corpus as jitter_corpus
from validate import wsl
def corpus():
 for n,base in enumerate(itertools.islice(jitter_corpus(),384)):
  f=bytearray(1484);f[:560]=bytes((i+n*7)&255 for i in range(560));f[0xe0:0x148]=base[184:288]
  f[0x150]=n%3;struct.pack_into('<3f',f,0x154,1000.,2000.,-300.);f[0x178]=n%4
  struct.pack_into('<fi',f,560+0x34,(0.,1.,100.)[(n//3)%3],(-1,0,1,2)[(n//5)%4]);f[1092:1276]=base[:184]
  f[1276+0x2c]=(n//7)%3;f[1276+0x4c]=(n//11)%3;struct.pack_into('<f',f,1276+0x84,(-1.,0.,1.)[(n//13)%3])
  f[1412:1452]=base[288:328];struct.pack_into('<4f',f,1452,.1,.2,.3,5.);f[1468:1484]=base[332:348]
  yield bytes(f)
def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);out=ROOT/'outputs/seeker-cm';src=ROOT/'fm-port/seeker-cm';tool=ref.parent/'tools';_,Budget=references(ref)
 plan=json.loads((out/'connected-mechanisms-plan.json').read_text());ledger=json.loads((out/'.benchmark-output.json').read_text())
 if ledger['total_limit']!=plan['ceiling_bytes']:raise ValueError('Wait for root to restore retained ceiling')
 budget=Budget(out,'ir-manager-launch-validation',limits={'summary':plan['summary_per_run'],'diagnostic':plan['diagnostic_per_run'],'total':plan['ceiling_bytes']},reason=plan['purpose'])
 oracle=IrLaunchOracle(ref,binary);fixtures=bytearray();answers=bytearray()
 for fixture in corpus():
  result=oracle.evaluate_launch(fixture);fixtures.extend(fixture);answers.extend(result)
  if len(fixtures)+len(answers)>1000000:raise ValueError('Launch corpus ceiling')
 for name,data in [('ir-manager-launch-fixtures.bin',fixtures),('ir-manager-launch-expected.bin',answers)]:
  if not budget.write(out/name,lambda f,d=data:f.write(d),kind='diagnostic'):raise ValueError('Launch evidence missing')
 checks={};flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno']
 def run(label,args,env=None):
  p=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':p.returncode,'stdout':p.stdout[-6000:],'stderr':p.stderr[-4000:]};return p.returncode==0
 if run('native_build',['wsl.exe','--exec','g++',*flags,wsl(src/'tools/ir_manager_launch_driver.cpp'),'-o',wsl(out/'ir-manager-launch-native')]):run('native',['wsl.exe','--exec',wsl(out/'ir-manager-launch-native'),wsl(out/'ir-manager-launch-fixtures.bin'),wsl(out/'ir-manager-launch-expected.bin')])
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/ir_manager_launch_driver.cpp'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/'ir-manager-launch.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),'ir-manager-launch','1484','576',str(tool/'live-browser/node_modules/playwright')],env)
 report={'cases':len(fixtures)//1484,'checks':checks,'pilot_bytes':2060,'corpus_bytes':len(fixtures)+len(answers),'original_code_sha256':oracle.hashes,
  'scope':'Full14402d9f0 reset plus144151960 optical jitter and real designation math. Complete560-byte state, exact seed advances, ray and channel callback order; supplied external ray/channel services.',
  'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),
  'sources':{str(p.relative_to(ROOT)):sha(p) for p in (src/'ir_manager_launch.h',src/'seeker_random.h',src/'tools/ir_manager_launch_driver.cpp',src/'tools/ir_manager_launch_oracle.py',Path(__file__))},
  'status':'pass' if len(checks)==4 and all(v['code']==0 for v in checks.values()) else 'fail'}
 budget.json(out/'ir-manager-launch-validation.json',report);print(json.dumps({'status':report['status'],'cases':report['cases'],'checks':checks}));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
