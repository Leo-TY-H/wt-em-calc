"""Prepared current launcher mass/drag comparison; root batch only."""
import hashlib,json,os,random,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from cm_loadout_mass_oracle import CmLoadoutMassOracle
from validate import wsl
def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);out=ROOT/'outputs/seeker-cm';src=ROOT/'fm-port/seeker-cm';tool=ref.parent/'tools';_,Budget=references(ref)
 plan=json.loads((out/'connected-mechanisms-plan.json').read_text());ceiling=plan['ceiling_bytes'];ledger=json.loads((out/'.benchmark-output.json').read_text())
 if ceiling!=150000000 or ledger['total_limit']!=ceiling:raise ValueError('Root connected-mechanisms budget must be active')
 budget=Budget(out,'cm-mass-validation',limits={'summary':1000000,'diagnostic':25000000,'total':ceiling},reason=plan['purpose']);oracle=CmLoadoutMassOracle(ref,binary);fixtures=bytearray();answers=bytearray();rng=random.Random(0x2610691413ef750)
 for n in range(256):
  f=bytearray(96);struct.pack_into('<3IiiI6f12f',f,0,n%3,(n//3)%3,(n//9)%3,(-1,0,1,30,32767)[n%5],(0,1,60,320)[n%4],2|(n%2)|((n%8)<<2),(.01,.09,.1,1.)[n%4],(.0,.15,3.)[n%3],5e-5,*[rng.uniform(-2,2) for _ in range(3)],*[rng.uniform(-2,2) for _ in range(12)]);result=oracle.evaluate(bytes(f));fixtures.extend(f);answers.extend(result)
  if n==0 and (len(f)+len(result))*256>1000000:raise ValueError('Mass corpus estimate exceeds compact ceiling')
 for name,data in [('cm-loadout-mass-fixtures.bin',fixtures),('cm-loadout-mass-expected.bin',answers)]:
  if not budget.write(out/name,lambda f,d=data:f.write(d),kind='diagnostic'):raise ValueError('Mass evidence incomplete')
 checks={};flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno']
 def run(label,args,env=None):
  r=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':r.returncode,'stdout':r.stdout[-6000:],'stderr':r.stderr[-4000:]};return r.returncode==0
 if run('native_build',['wsl.exe','--exec','g++',*flags,wsl(src/'tools/cm_loadout_mass_driver.cpp'),'-o',wsl(out/'cm-loadout-mass-native')]):run('native',['wsl.exe','--exec',wsl(out/'cm-loadout-mass-native'),wsl(out/'cm-loadout-mass-fixtures.bin'),wsl(out/'cm-loadout-mass-expected.bin')])
 lib=tool/'emsdk/upstream/emscripten/cache/sysroot/lib/wasm32-emscripten'
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/cm_loadout_mass_driver.cpp'),str(lib/'libc.a'),str(lib/'libcompiler_rt.a'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/'cm-loadout-mass.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),'cm-loadout-mass','96','24',str(tool/'live-browser/node_modules/playwright')],env)
 names=['cm_loadout_mass.h','tools/cm_loadout_mass_driver.cpp','tools/cm_loadout_mass_oracle.py','tools/cm_loadout_mass_validate.py'];report={'status':'pass' if len(checks)==4 and all(r['code']==0 for r in checks.values()) else 'fail','cases':256,'pilot_bytes':120,'corpus_bytes':len(fixtures)+len(answers),'checks':checks,'original_code_sha256':oracle.hashes,'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),'sources':{str((src/name).relative_to(ROOT)):sha(src/name) for name in names},'scope':'Complete1413ef750 mass/CM-offset and1413ef900 drag leaves with inline/indirect first-ammo entries, override/base IDs and registry sign halves. Supplied loaded resource mass, gun counts/frame. Does not certify count producer, FM aggregation caller/order or selected physical loadout.'}
 budget.json(out/'cm-loadout-mass-validation.json',report);print(json.dumps({'status':report['status'],'cases':256,'checks':checks}));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
