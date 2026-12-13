import hashlib,json,os,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from program_oracle import ProgramOracle
from validate import wsl

def corpus():
 dt_values=(0.,1./48.,.1,1.,-.01)
 timer_values=(-1.,-0.,0.,1./48.,.1,1.)
 for n in range(4096):
  dt=dt_values[(n//24)%5];timer=timer_values[n%6];series=timer_values[(n//6)%6]
  count=(-1,0,1,2,5)[(n//36)%5];period=(0.,.01,.1,1.)[(n//180)%4];gap=(0.,.1,1.)[(n//720)%3]
  yield struct.pack('<2fi2fifI2I4B',timer,series,count,period,gap,(0,1,2,5)[(n//3)%4],dt,(0,1,2,3,0xffffffff)[(n//120)%5],0xa5a5a5a5,0x5a5a5a5a,n%2,0xa4,0x36,0x7c)

def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);tool=ref.parent/'tools';out=ROOT/'outputs/seeker-cm'
 _,Budget=references(ref);budget=Budget(out,'countermeasure-program-validation');oracle=ProgramOracle(ref,binary)
 fixtures=bytearray();answers=bytearray();n=0
 for f in corpus():
  answers.extend(oracle.evaluate_program(f));fixtures.extend(f);n+=1
  if n==64 and (len(fixtures)+len(answers))*64>25000000:raise ValueError('Pilot exceeds budget')
  if n%512==0:print(json.dumps({'original_cases':n,'ticks':n*64}),flush=True)
 for name,data in [('program-fixtures.bin',fixtures),('program-expected.bin',answers)]:budget.write(out/name,lambda f,d=data:f.write(d),kind='diagnostic')
 src=ROOT/'fm-port/seeker-cm';flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno'];checks={}
 def run(label,args,env=None):
  r=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':r.returncode,'stdout':r.stdout[-4000:],'stderr':r.stderr[-4000:]};return r.returncode==0
 if run('native_build',['wsl.exe','--','g++',*flags,wsl(src/'tools/program_driver.cpp'),'-o',wsl(out/'program-native')]):run('native',['wsl.exe','--',wsl(out/'program-native'),wsl(out/'program-fixtures.bin'),wsl(out/'program-expected.bin')])
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/program_driver.cpp'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/'program.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),'program','44','1792',str(tool/'live-browser/node_modules/playwright')],env)
 report={'cases':n,'ticks':n*64,'trigger_calls':oracle.trigger_count,'checks':checks,'scope':'Complete current periodic scheduler and trigger-bit leaves, original instructions at every tick; outer admission, toggle eligibility, dispenser execution and ammunition consumption not covered',
  'original_code_sha256':oracle.hashes,'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),
  'sources':{str(p.relative_to(ROOT)):sha(p) for p in (src/'countermeasure_program.h',src/'tools/program_driver.cpp',src/'tools/program_oracle.py',Path(__file__))},
  'status':'pass' if len(checks)==4 and all(c['code']==0 for c in checks.values()) else 'fail'}
 budget.json(out/'program-validation.json',report);print(json.dumps(report));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
