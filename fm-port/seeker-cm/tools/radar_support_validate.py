"""Bounded end-batch support for radar source/cache original-code checks."""
import hashlib,json,os,subprocess
from pathlib import Path
from common import ROOT,references,sha
from validate import wsl
def validate(ref,binary,name,driver,oracle_factory,fixtures_factory,input_size,output_size,corpus_limit,sources,scope,extra_sources=()):
 out=ROOT/'outputs/seeker-cm';src=ROOT/'fm-port/seeker-cm';tool=ref.parent/'tools';_,Budget=references(ref)
 plan=json.loads((out/'connected-mechanisms-plan.json').read_text());ledger=json.loads((out/'.benchmark-output.json').read_text())
 if ledger['total_limit']!=plan['ceiling_bytes']:raise ValueError('Wait for retained workstream ceiling')
 budget=Budget(out,name+'-validation',limits={'summary':1000000,'diagnostic':25000000,'total':plan['ceiling_bytes']},reason=plan['purpose']);fixtures=bytearray();answers=bytearray();oracle=None;f=None;failure=None;history=[];report_path=out/(name+'-validation.json')
 if report_path.exists():
  old=json.loads(report_path.read_text());history=old.get('failure_history',[])
  if old.get('oracle_failure'):history=history+[old['oracle_failure']]
 try:
  oracle=oracle_factory(ref,binary)
  for f in fixtures_factory():
   result=oracle.evaluate(f)
   if len(f)!=input_size or len(result)!=output_size:raise ValueError('Numerical wire length')
   fixtures.extend(f);answers.extend(result)
   if len(fixtures)+len(answers)>corpus_limit:raise ValueError('Retained radar corpus ceiling')
 except Exception as exc:
  failure={'phase':'original oracle','completed_cases':len(fixtures)//input_size,'cause':type(exc).__name__+': '+str(exc)[:1500]}
  if oracle is not None and getattr(oracle,'m',None):
   from unicorn import x86_const as x
   failure['rip']=hex(oracle.m.reg_read(x.UC_X86_REG_RIP))
 finally:
  if getattr(oracle,'native_math',None):oracle.native_math.close()
 if failure:
  if f is not None:
   path=out/(name+'-failure-input.bin')
   if len(f)>input_size:raise ValueError('Failure fixture exceeds declared wire')
   if budget.write(path,lambda stream:stream.write(f),kind='diagnostic'):failure.update(input_path=str(path.relative_to(ROOT)),input_sha256=hashlib.sha256(f).hexdigest())
  budget.json(report_path,{'status':'fail','cases':len(fixtures)//input_size,'oracle_failure':failure,'failure_history':history,'scope':scope,'original_code_sha256':getattr(oracle,'hashes',{})});print(json.dumps(failure));budget.finish();return 1
 for suffix,data in [('fixtures.bin',fixtures),('expected.bin',answers)]:
  if not budget.write(out/(name+'-'+suffix),lambda stream,d=data:stream.write(d),kind='diagnostic'):raise ValueError('Numerical evidence not retained')
 checks={};flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno'];driver=src/'tools'/driver
 def run(label,args,env=None):
  r=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':r.returncode,'stdout':r.stdout[-6000:],'stderr':r.stderr[-4000:]};return r.returncode==0
 if run('native_build',['wsl.exe','--exec','g++',*flags,wsl(driver),*[wsl(p) for p in extra_sources],'-o',wsl(out/(name+'-native'))]):run('native',['wsl.exe','--exec',wsl(out/(name+'-native')),wsl(out/(name+'-fixtures.bin')),wsl(out/(name+'-expected.bin'))])
 lib=tool/'emsdk/upstream/emscripten/cache/sysroot/lib/wasm32-emscripten'
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(driver),*[str(p) for p in extra_sources],str(lib/'libc.a'),str(lib/'libcompiler_rt.a'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/(name+'.wasm'))]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),name,str(input_size),str(output_size),str(tool/'live-browser/node_modules/playwright')],env)
 evidence_errors=oracle.evidence_errors() if hasattr(oracle,'evidence_errors') else []
 report={'status':'pass' if not evidence_errors and len(checks)==4 and all(v['code']==0 for v in checks.values()) else 'fail','cases':len(fixtures)//input_size,'checks':checks,'evidence_errors':evidence_errors,'oracle_work':oracle.evidence() if hasattr(oracle,'evidence') else {},'pilot_bytes':input_size+output_size,'corpus_bytes':len(fixtures)+len(answers),'original_code_sha256':oracle.hashes,'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),'scope':scope,'sources':{str(p.relative_to(ROOT)):sha(p) for p in [src/s for s in sources]+[driver,Path(__file__),*extra_sources]}}
 report['failure_history']=history
 budget.json(report_path,report);print(json.dumps({'status':report['status'],'cases':report['cases'],'checks':checks}));return max(budget.finish(),report['status']!='pass')
