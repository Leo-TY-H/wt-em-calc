"""Prepared full common-initializer comparison; root coordinated batch only."""
import hashlib,json,os,random,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from cm_factory_initialize_oracle import CmFactoryInitializeOracle
from validate import wsl
def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);out=ROOT/'outputs/seeker-cm';src=ROOT/'fm-port/seeker-cm';tool=ref.parent/'tools';_,Budget=references(ref)
 plan=json.loads((out/'connected-mechanisms-plan.json').read_text());ceiling=plan['ceiling_bytes'];ledger=json.loads((out/'.benchmark-output.json').read_text())
 if ceiling!=150000000 or ledger['total_limit']!=ceiling:raise ValueError('Root connected-mechanisms budget must be active')
 budget=Budget(out,'cm-initializer-validation',limits={'summary':1000000,'diagnostic':25000000,'total':ceiling},reason=plan['purpose']);oracle=CmFactoryInitializeOracle(ref,binary);fixtures=bytearray();answers=bytearray();rng=random.Random(0x26106914142f3c0)
 for n in range(256):
  f=bytearray(160);epoch=rng.randrange(0,0x80000000);flags=n%32;expected_epoch=epoch|((flags>>1)&1)
  struct.pack_into('<8I',f,0,epoch,expected_epoch if n%3 else expected_epoch^2,flags,(n//2)%4,n%8,(n//4)%3,rng.getrandbits(32),rng.getrandbits(32));struct.pack_into('<f5I3d',f,32,(-2.,0.,1.,3.)[(n//16)%4],(n//3)%2,(n//5)%2,(n//7)%2,(n//9)%2,(n//11)%3,1.00000001,2.5,-3.5)
  struct.pack_into('<II',f,84,rng.getrandbits(32),n%2);struct.pack_into('<14f',f,96,*[rng.uniform(-10,10) for _ in range(14)])
  result=oracle.evaluate(bytes(f));fixtures.extend(f);answers.extend(result)
  if n==0 and (len(f)+len(result))*256>1000000:raise ValueError('Initializer corpus estimate exceeds compact ceiling')
 for name,data in [('cm-factory-initialize-fixtures.bin',fixtures),('cm-factory-initialize-expected.bin',answers)]:
  if not budget.write(out/name,lambda f,d=data:f.write(d),kind='diagnostic'):raise ValueError('Initializer evidence incomplete')
 checks={};flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno']
 def run(label,args,env=None):
  r=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':r.returncode,'stdout':r.stdout[-6000:],'stderr':r.stderr[-4000:]};return r.returncode==0
 if run('native_build',['wsl.exe','--exec','g++',*flags,wsl(src/'tools/cm_factory_initialize_driver.cpp'),'-o',wsl(out/'cm-factory-initialize-native')]):run('native',['wsl.exe','--exec',wsl(out/'cm-factory-initialize-native'),wsl(out/'cm-factory-initialize-fixtures.bin'),wsl(out/'cm-factory-initialize-expected.bin')])
 lib=tool/'emsdk/upstream/emscripten/cache/sysroot/lib/wasm32-emscripten'
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/cm_factory_initialize_driver.cpp'),str(lib/'libc.a'),str(lib/'libcompiler_rt.a'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/'cm-factory-initialize.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),'cm-factory-initialize','160','160',str(tool/'live-browser/node_modules/playwright')],env)
 names=['cm_factory_initialize.h','cm_motion.h','cm_attachment_getter.h','tools/cm_factory_initialize_driver.cpp','tools/cm_factory_initialize_oracle.py','tools/cm_factory_initialize_validate.py']
 report={'status':'pass' if len(checks)==4 and all(r['code']==0 for r in checks.values()) else 'fail','cases':256,'pilot_bytes':320,'corpus_bytes':len(fixtures)+len(answers),'checks':checks,'original_code_sha256':oracle.hashes,'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),'sources':{str((src/name).relative_to(ROOT)):sha(src/name) for name in names},'scope':'Complete14142f3c0 original instructions with supplied owner resolution, properties, attached-provider and animation services. Clock branches, lag/reset/side values and virtual call order are original; body mutation by the first callback verifies the retained frame snapshot in the second callback.'}
 budget.json(out/'cm-factory-initialize-validation.json',report);print(json.dumps({'status':report['status'],'cases':256,'checks':checks}));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
