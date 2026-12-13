"""Compare the current geometry-derived signature cache producer."""
import hashlib,json,os,random,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from rcs_oracle import RcsOracle
from validate import wsl

def corpus():
 rng=random.Random(0x26106914141c406)
 coefficient=struct.unpack('<f',struct.pack('<I',0x3bb86968))[0]
 exponent=struct.unpack('<f',struct.pack('<I',0x3ff33333))[0]
 for n in range(2048):
  caliber,length=((.026,.08),(.05,.2),(rng.uniform(.004,.4),rng.uniform(.005,12.)))[n%3]
  yield struct.pack('<4fI',caliber,length,coefficient if n%5 else .2,exponent if n%7 else 2.,n%2)

def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);tool=ref.parent/'tools';out=ROOT/'outputs/seeker-cm';src=ROOT/'fm-port/seeker-cm'
 _,Budget=references(ref);budget=Budget(out,'projectile-rcs-cache-validation');oracle=RcsOracle(ref,binary)
 fixtures=bytearray();answers=bytearray();count=0
 try:
  for f in corpus():
   answers.extend(oracle.evaluate_rcs(f));fixtures.extend(f);count+=1
   if count==1 and (len(fixtures)+len(answers))*2048>1000000:raise ValueError('RCS pilot budget')
 finally:
  if oracle.native_power:oracle.native_power.close()
 for name,data in [('rcs-fixtures.bin',fixtures),('rcs-expected.bin',answers)]:budget.write(out/name,lambda f,d=data:f.write(d),kind='diagnostic')
 flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno'];checks={}
 def run(label,args,env=None):
  r=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':r.returncode,'stdout':r.stdout[-4000:],'stderr':r.stderr[-4000:]};return r.returncode==0
 if run('native_build',['wsl.exe','--exec','g++',*flags,wsl(src/'tools/rcs_driver.cpp'),'-o',wsl(out/'rcs-native')]):run('native',['wsl.exe','--exec',wsl(out/'rcs-native'),wsl(out/'rcs-fixtures.bin'),wsl(out/'rcs-expected.bin')])
 lib=tool/'emsdk/upstream/emscripten/cache/sysroot/lib/wasm32-emscripten'
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/rcs_driver.cpp'),str(lib/'libc.a'),str(lib/'libcompiler_rt.a'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/'rcs.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),'rcs','20','8',str(tool/'live-browser/node_modules/playwright')],env)
 report={'cases':count,'checks':checks,'scope':'14141c406..42c after successful geometry resolution; original scalar power SSE/AVX paths. Explicit coefficient/exponent globals; positive normal geometry sum. Parent resource resolution and runtime global initialization remain unverified.',
  'original_code_sha256':oracle.hashes,'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),
  'sources':{str(p.relative_to(ROOT)):sha(p) for p in (src/'projectile_rcs.h',src/'thermal.h',src/'power_tables.h',src/'tools/rcs_driver.cpp',src/'tools/rcs_oracle.py',src/'tools/native_power_windows.py',src/'tools/component_check.cjs',Path(__file__))},
  'status':'pass' if len(checks)==4 and all(c['code']==0 for c in checks.values()) else 'fail'}
 budget.json(out/'rcs-validation.json',report);print(json.dumps({'cases':count,'status':report['status'],'checks':{k:{'code':v['code'],'stdout':v['stdout'],'stderr':v['stderr']} for k,v in checks.items()}}));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
