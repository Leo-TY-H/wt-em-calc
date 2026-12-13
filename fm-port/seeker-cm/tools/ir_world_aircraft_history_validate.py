"""End-batch current aircraft history publication and correction insertion."""
import hashlib,json,os,random,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from ir_world_aircraft_history_oracle import IrAircraftHistoryOracle
from validate import wsl
def corpus():
 rng=random.Random(0x261069140decb20)
 for n in range(486):
  f=bytearray(716);count=n%9;first=(n//9)%9;base=(0.,10.,100000.)[(n//81)%3]
  for logical in range(9):
   i=(first+logical)%9;values=[rng.uniform(-1e6,1e6) for _ in range(3)];velocity=[rng.uniform(-500,500) for _ in range(3)]
   struct.pack_into('<4d7fI',f,i*64,base+logical*.1,*values,*velocity,0.,0.,0.,1.,0xfeed0000+i)
  struct.pack_into('<3I3f',f,576,first,(first+count)%9,count,-1.,-2.,-3.)
  times=(base-1.,base,base+.05,base+.1,base+max(0,count-1)*.1,base+count*.1,base+9.,base+.25,base+.35)
  struct.pack_into('<4d7f2I6d',f,600,times[(n//54)%9],1e9+.01,2000.0000001,-1e9-.01,100.,200.,300.,.1,.2,.3,.9,0x1000000 if n%3==0 else 0,(n//4)%2,1.0000000001,2.0000000001,3.0000000001,-10.00000001,-20.00000001,-30.00000001)
  yield bytes(f)
def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);out=ROOT/'outputs/seeker-cm';src=ROOT/'fm-port/seeker-cm';tool=ref.parent/'tools';_,Budget=references(ref)
 plan=json.loads((out/'connected-mechanisms-plan.json').read_text());ledger=json.loads((out/'.benchmark-output.json').read_text())
 if ledger['total_limit']!=plan['ceiling_bytes']:raise ValueError('Wait for root to restore retained ceiling')
 budget=Budget(out,'ir-world-aircraft-history-validation',limits={'summary':plan['summary_per_run'],'diagnostic':plan['diagnostic_per_run'],'total':plan['ceiling_bytes']},reason=plan['purpose'])
 oracle=IrAircraftHistoryOracle(ref,binary);fixtures=bytearray();answers=bytearray()
 for fixture in corpus():
  result=oracle.evaluate_history(fixture);fixtures.extend(fixture);answers.extend(result)
  if len(fixtures)+len(answers)>1000000:raise ValueError('Aircraft history corpus ceiling')
 prefix='ir-world-aircraft-history'
 for suffix,data in [('fixtures.bin',fixtures),('expected.bin',answers)]:
  if not budget.write(out/(prefix+'-'+suffix),lambda f,d=data:f.write(d),kind='diagnostic'):raise ValueError('Aircraft history evidence missing')
 checks={};flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno']
 def run(label,args,env=None):
  p=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':p.returncode,'stdout':p.stdout[-6000:],'stderr':p.stderr[-4000:]};return p.returncode==0
 if run('native_build',['wsl.exe','--exec','g++',*flags,wsl(src/'tools/ir_world_aircraft_history_driver.cpp'),'-o',wsl(out/(prefix+'-native'))]):run('native',['wsl.exe','--exec',wsl(out/(prefix+'-native')),wsl(out/(prefix+'-fixtures.bin')),wsl(out/(prefix+'-expected.bin'))])
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/ir_world_aircraft_history_driver.cpp'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/(prefix+'.wasm'))]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),prefix,'716','604',str(tool/'live-browser/node_modules/playwright')],env)
 report={'cases':len(fixtures)//716,'checks':checks,'pilot_bytes':1320,'corpus_bytes':len(fixtures)+len(answers),'original_code_sha256':oracle.hashes,
  'scope':'Full140decb20 with9-slot ring, every occupancy/first slot, stale/equal/in-order/correction timestamps and exact preserved padding. Source publishing callsite and reset scheduling are independently traced, not emulated by this leaf corpus.',
  'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),
  'sources':{str(p.relative_to(ROOT)):sha(p) for p in (src/'ir_world_aircraft_history.h',src/'ir_world_aircraft_pose.h',src/'tools/ir_world_aircraft_history_driver.cpp',src/'tools/ir_world_aircraft_history_oracle.py',Path(__file__))},
  'status':'pass' if len(checks)==4 and all(v['code']==0 for v in checks.values()) else 'fail'}
 budget.json(out/(prefix+'-validation.json'),report);print(json.dumps({'status':report['status'],'cases':report['cases'],'checks':checks}));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
