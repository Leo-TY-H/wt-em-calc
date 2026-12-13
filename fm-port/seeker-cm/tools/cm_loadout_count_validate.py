"""Prepared current group count allocation comparison; root batch only."""
import hashlib,json,os,random,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from cm_loadout_count_oracle import CmLoadoutCountOracle
from validate import wsl
def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);out=ROOT/'outputs/seeker-cm';src=ROOT/'fm-port/seeker-cm';tool=ref.parent/'tools';_,Budget=references(ref)
 plan=json.loads((out/'connected-mechanisms-plan.json').read_text());ceiling=plan['ceiling_bytes'];ledger=json.loads((out/'.benchmark-output.json').read_text())
 if ceiling!=150000000 or ledger['total_limit']!=ceiling:raise ValueError('Root connected-mechanisms budget must be active')
 budget=Budget(out,'cm-count-validation',limits={'summary':1000000,'diagnostic':25000000,'total':ceiling},reason=plan['purpose']);oracle=CmLoadoutCountOracle(ref,binary);fixtures=bytearray();answers=bytearray();rng=random.Random(0x261069141466ba0)
 for n in range(512):
  remaining=(-1,0,1,7,30,61,640,32767)[n%8];requested=(-1,0,1,3,60,201,640,2147483647)[(n//8)%8];cartridge=(0,1,2,3,8,-1)[n%6];replicas=(0,1,2,3,4,-1)[(n//6)%6]
  f=struct.pack('<4i2I8Bi',remaining,requested,cartridge,replicas,77,66,(n//128)%2,(n//64)%2,(n//32)%2,(n//16)%2,(n//4)%2,(0,128,1)[n%3],n%2,(n//2)%2,(0,6,7,8,9)[n%5])
  result=oracle.evaluate(f);fixtures.extend(f);answers.extend(result)
  if n==0 and (len(f)+len(result))*512>1000000:raise ValueError('Count corpus estimate exceeds compact ceiling')
 for name,data in [('cm-loadout-count-fixtures.bin',fixtures),('cm-loadout-count-expected.bin',answers)]:
  if not budget.write(out/name,lambda f,d=data:f.write(d),kind='diagnostic'):raise ValueError('Mass evidence incomplete')
 checks={};flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno']
 def run(label,args,env=None):
  r=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':r.returncode,'stdout':r.stdout[-6000:],'stderr':r.stderr[-4000:]};return r.returncode==0
 if run('native_build',['wsl.exe','--exec','g++',*flags,wsl(src/'tools/cm_loadout_count_driver.cpp'),'-o',wsl(out/'cm-loadout-count-native')]):run('native',['wsl.exe','--exec',wsl(out/'cm-loadout-count-native'),wsl(out/'cm-loadout-count-fixtures.bin'),wsl(out/'cm-loadout-count-expected.bin')])
 lib=tool/'emsdk/upstream/emscripten/cache/sysroot/lib/wasm32-emscripten'
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/cm_loadout_count_driver.cpp'),str(lib/'libc.a'),str(lib/'libcompiler_rt.a'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/'cm-loadout-count.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),'cm-loadout-count','36','16',str(tool/'live-browser/node_modules/playwright')],env)
 names=['cm_loadout_count.h','tools/cm_loadout_count_driver.cpp','tools/cm_loadout_count_oracle.py','tools/cm_loadout_count_validate.py'];report={'status':'pass' if len(checks)==4 and all(r['code']==0 for r in checks.values()) else 'fail','cases':512,'pilot_bytes':52,'corpus_bytes':len(fixtures)+len(answers),'checks':checks,'original_code_sha256':oracle.hashes,'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),'sources':{str((src/name).relative_to(ROOT)):sha(src/name) for name in names},'scope':'Original current141466ba0..141466cfe first-pattern count allocation slice, preserving signed IDIV, unsigned replica threshold, native wrap and conditional unlimited sentinel. Explicit parent fields; no selected row parser or outer resource reload claim.'}
 budget.json(out/'cm-loadout-count-validation.json',report);print(json.dumps({'status':report['status'],'cases':512,'checks':checks}));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
