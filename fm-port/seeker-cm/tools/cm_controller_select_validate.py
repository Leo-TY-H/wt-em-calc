"""Prepared current CM paired-selector comparison; root batch only."""
import gzip,hashlib,json,os,random,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from cm_controller_select_oracle import CmControllerSelectOracle
from validate import wsl
def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);out=ROOT/'outputs/seeker-cm';src=ROOT/'fm-port/seeker-cm';tool=ref.parent/'tools';_,Budget=references(ref)
 plan=json.loads((out/'connected-mechanisms-plan.json').read_text());ceiling=plan['ceiling_bytes'];ledger=json.loads((out/'.benchmark-output.json').read_text())
 if ceiling!=150000000 or ledger['total_limit']!=ceiling:raise ValueError('Root connected-mechanisms budget must be active')
 budget=Budget(out,'cm-paired-selector-validation',limits={'summary':1000000,'diagnostic':25000000,'total':ceiling},reason=plan['purpose']);oracle=CmControllerSelectOracle(ref,binary);fixtures=bytearray();answers=bytearray();rng=random.Random(0x261069141489de0)
 catalogue=json.loads(gzip.decompress((out/'cm-catalogue.json.gz').read_bytes()));mounts=[m['entry'] for a in catalogue['aircraft'] for m in a['mounts']]
 for n in range(256):
  f=bytearray(1088);count=n%9;mask=(n//9)%4;flags=(n//3)%32
  struct.pack_into('<6IfI2fI',f,0,count,mask&1,mask&2,(0,1,2,3,6,255)[n%6],flags,(n//5)%4,1.,0,.02083333395421505,10.5,int(n%7==0))
  for i in range(8):
   at=64+i*128;groups=rng.randrange(1,5);entry=mounts[(n*8+i)%len(mounts)];separate=bool(entry.get('separate',not entry.get('external',False)))
   bits=1|(int(separate)<<1)|((n%2 if n>=192 else 0)<<2)|(int(rng.randrange(7)==0)<<3)
   struct.pack_into('<9I2f4I',f,at,int(rng.randrange(9)!=0),groups,rng.randrange(groups),(0,1,255)[(i+n)%3],(i+n)%2,(i+n//2)%2,rng.randrange(0,32),bits,2,(0.,1.,-1.)[(n+i)%3],float((i+n)%2),int(rng.randrange(9)==0),(n+i)%4,0xffffffff if (n+i)%3 else 0,(n+i)%4)
   struct.pack_into('<I',f,at+60,(n+i)%32)
   for j in range(4):
    first,second=((1,0),(0,1),(1,1),(0,0))[(n+i+j)%4];struct.pack_into('<3i',f,at+64+j*12,rng.randrange(0,31),first,second)
  result=oracle.evaluate(bytes(f));fixtures.extend(f);answers.extend(result)
  if n==0 and (len(f)+len(result))*256>1000000:raise ValueError('Selector corpus estimate exceeds compact ceiling')
 for name,data in [('cm-controller-select-fixtures.bin',fixtures),('cm-controller-select-expected.bin',answers)]:
  if not budget.write(out/name,lambda f,d=data:f.write(d),kind='diagnostic'):raise ValueError('Selector evidence incomplete')
 checks={};flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno']
 def run(label,args,env=None):
  r=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':r.returncode,'stdout':r.stdout[-6000:],'stderr':r.stderr[-4000:]};return r.returncode==0
 if run('native_build',['wsl.exe','--exec','g++',*flags,wsl(src/'tools/cm_controller_select_driver.cpp'),'-o',wsl(out/'cm-controller-select-native')]):run('native',['wsl.exe','--exec',wsl(out/'cm-controller-select-native'),wsl(out/'cm-controller-select-fixtures.bin'),wsl(out/'cm-controller-select-expected.bin')])
 lib=tool/'emsdk/upstream/emscripten/cache/sysroot/lib/wasm32-emscripten'
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/cm_controller_select_driver.cpp'),str(lib/'libc.a'),str(lib/'libcompiler_rt.a'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/'cm-controller-select.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),'cm-controller-select','1088','2048',str(tool/'live-browser/node_modules/playwright')],env)
 names=['cm_controller_select.h','tools/cm_controller_select_driver.cpp','tools/cm_controller_select_oracle.py','tools/cm_controller_select_validate.py']
 report={'status':'pass' if len(checks)==4 and all(r['code']==0 for r in checks.values()) else 'fail','cases':256,'pilot_bytes':3136,'corpus_bytes':len(fixtures)+len(answers),'checks':checks,'original_code_sha256':oracle.hashes,'catalogue_sha256':sha(out/'cm-catalogue.json.gz'),'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),'sources':{str((src/name).relative_to(ROOT)):sha(src/name) for name in names},'scope':'Original141485310 paired-selector counterpart at channel14, with actual1413e13d0 inline queue and actual parameter getter leaves. Supplied damage/admission/count-setter/pose/allocator services preserve and compare full bounded call sequence and queue state. Current mount separate flags included; inventory counts are synthetic runtime states. Player notification paths, upstream141489de0 release-limit gate and selected-loadout construction are not certified by this suite.'}
 budget.json(out/'cm-controller-select-validation.json',report);print(json.dumps({'status':report['status'],'cases':256,'checks':checks}));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
