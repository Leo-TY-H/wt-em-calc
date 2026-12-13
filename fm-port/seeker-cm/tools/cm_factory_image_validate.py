"""Prepared original fresh Rocket image comparison; root coordinated batch."""
import hashlib,json,os,random,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from cm_factory_image_oracle import CmFactoryImageOracle
from validate import wsl
def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);out=ROOT/'outputs/seeker-cm';src=ROOT/'fm-port/seeker-cm';tool=ref.parent/'tools';_,Budget=references(ref)
 plan=json.loads((out/'connected-mechanisms-plan.json').read_text());ceiling=plan['ceiling_bytes'];ledger=json.loads((out/'.benchmark-output.json').read_text())
 if ceiling!=150000000 or ledger['total_limit']!=ceiling:raise ValueError('Root connected-mechanisms budget must be active')
 budget=Budget(out,'cm-fresh-image-validation',limits={'summary':1000000,'diagnostic':25000000,'total':ceiling},reason=plan['purpose']);oracle=CmFactoryImageOracle(ref,binary);fixtures=bytearray();answers=bytearray();rng=random.Random(0x261069141439a30)
 for n in range(192):
  f=bytearray(96);base=oracle.base;struct.pack_into('<5QII2fB',f,0,base+0x20000,base+0x61000,base+0x50000,base+0x23000,base+0x24000,rng.getrandbits(32),(0,1,1234567,0xffffffff,rng.getrandbits(32))[n%5],(1.,18300.,30000.)[n%3],(1.,1.225,1.5)[(n//3)%3],(0,0xa5,0xff)[n%3])
  f[57]=int(n>=96);f[58]=n%2;struct.pack_into('<2f',f,60,(-1.,0.,1.)[n%3],(.125,.25,1.)[n%3]);result=oracle.evaluate(bytes(f));fixtures.extend(f);answers.extend(result)
  if n==0 and (len(f)+len(result))*192>1000000:raise ValueError('Fresh constructor corpus exceeds compact ceiling')
 for name,data in [('cm-factory-image-fixtures.bin',fixtures),('cm-factory-image-expected.bin',answers)]:
  if not budget.write(out/name,lambda f,d=data:f.write(d),kind='diagnostic'):raise ValueError('Fresh constructor evidence incomplete')
 checks={};flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno']
 def run(label,args,env=None):
  r=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':r.returncode,'stdout':r.stdout[-6000:],'stderr':r.stderr[-4000:]};return r.returncode==0
 if run('native_build',['wsl.exe','--exec','g++',*flags,wsl(src/'tools/cm_factory_image_driver.cpp'),'-o',wsl(out/'cm-factory-image-native')]):run('native',['wsl.exe','--exec',wsl(out/'cm-factory-image-native'),wsl(out/'cm-factory-image-fixtures.bin'),wsl(out/'cm-factory-image-expected.bin')])
 lib=tool/'emsdk/upstream/emscripten/cache/sysroot/lib/wasm32-emscripten'
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/cm_factory_image_driver.cpp'),str(lib/'libc.a'),str(lib/'libcompiler_rt.a'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/'cm-factory-image.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),'cm-factory-image','96','2176',str(tool/'live-browser/node_modules/playwright')],env)
 names=['cm_factory_image.h','cm_factory_reset.h','cm_factory_bind.h','cm_factory_setup.h','tools/cm_factory_image_driver.cpp','tools/cm_factory_image_oracle.py','tools/cm_factory_image_validate.py']
 report={'status':'pass' if len(checks)==4 and all(r['code']==0 for r in checks.values()) else 'fail','cases':192,'case_types':{'fresh_to_bind_boundary':96,'fresh_through_successful_bind':96},'pilot_bytes':2272,'corpus_bytes':len(fixtures)+len(answers),'checks':checks,'original_code_sha256':oracle.hashes,'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),'sources':{str((src/name).relative_to(ROOT)):sha(src/name) for name in names},'scope':'Original factory/base/reset/helper constructors and ownership transfer; first96cases stop at first bind, next96 execute successful property bind and second reset before stopping at its return to the factory. All2056 object bytes,24/88helper bytes, shared RNG and bind identity compared. Allocator/memset, empty geometry-row memcpy and effect-binding child services supplied. Synthetic loaded geometry/property registries are fixtures; complete later factory/scene creation is not claimed.'}
 budget.json(out/'cm-factory-image-validation.json',report);print(json.dumps({'status':report['status'],'cases':192,'checks':checks}));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
