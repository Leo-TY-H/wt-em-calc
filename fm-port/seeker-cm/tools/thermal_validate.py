import hashlib,json,os,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from corpus import cases
from native_oracle import Oracle
from validate import wsl

def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);tool=ref.parent/'tools';out=ROOT/'outputs/seeker-cm'
 _,Budget=references(ref);budget=Budget(out,'thermal-validation');oracle=Oracle(ref,binary)
 fixtures=bytearray();answers=bytearray();n=0
 for name,p,q in cases():
  if n==1536:break
  q=bytearray(q);struct.pack_into('<II',q,0,4,0x3ff);struct.pack_into('<I',q,60,0x3ff);struct.pack_into('<I',q,68,1)
  height=(-500.,0.,2500.,5000.,7500.,10000.,18000.,18300.,24000.)[n%9]
  settings=(height,18300.,(250.,288.16,310.)[(n//9)%3],.00313,(0.,1.,2.5,10.)[(n//27)%4])
  allrows=[(0.,.0002,.8),(5000.,.0002,1.1),(10000.,.0001,.4),(20000.,0.,.2)]
  rows=allrows[:(0,1,2,4)[(n//108)%4]]
  dispatch=(n//3)%2
  result=oracle.evaluate(p,bytes(q),(*settings,rows),cpu_dispatch=dispatch)
  fixture=p+q+struct.pack('<5fI',*settings,len(rows)|(dispatch<<31))+b''.join(struct.pack('<3f',*r) for r in rows)+bytes((16-len(rows))*12)
  fixtures.extend(fixture);answers.extend(struct.pack('<I',0)+result);n+=1
  if n==64 and (len(fixtures)+len(answers))*24>25_000_000:raise ValueError('Pilot exceeds budget')
 for name,data in [('thermal-fixtures.bin',fixtures),('thermal-expected.bin',answers)]:budget.write(out/name,lambda f,d=data:f.write(d),kind='diagnostic')
 src=ROOT/'fm-port/seeker-cm';flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno'];checks={}
 def run(label,args,env=None):
  r=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':r.returncode,'stdout':r.stdout[-4000:],'stderr':r.stderr[-4000:]};return r.returncode==0
 if run('native_build',['wsl.exe','--','g++',*flags,wsl(src/'signature.cpp'),wsl(src/'tools/thermal_driver.cpp'),'-o',wsl(out/'thermal-native')]):run('native',['wsl.exe','--',wsl(out/'thermal-native'),wsl(out/'thermal-fixtures.bin'),wsl(out/'thermal-expected.bin')])
 syslib=tool/'emsdk/upstream/emscripten/cache/sysroot/lib/wasm32-emscripten'
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'signature.cpp'),str(src/'tools/thermal_driver.cpp'),str(syslib/'libc.a'),str(syslib/'libcompiler_rt.a'),'-Wl,--no-entry','-Wl,--export=thermal_input','-Wl,--export=thermal_output','-Wl,--export=thermal_evaluate','-o',str(out/'thermal.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/thermal_check.cjs'),str(out),str(tool/'live-browser/node_modules/playwright')],env)
 native_calls=oracle.native_power.calls if oracle.native_power else 0
 if oracle.native_power:oracle.native_power.close()
 report={'cases':n,'checks':checks,'native_avx_power_calls':native_calls,'scope':'Current full record with supplied thermal globals/curve; original SSE instructions in Unicorn and AVX/FMA instructions in private Windows test process; MXCSR 0x1f80','input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),'source_hashes':{str(p.relative_to(ROOT)):sha(p) for p in src.rglob('*') if p.is_file() and '__pycache__' not in str(p)},'status':'pass' if len(checks)==4 and all(c['code']==0 for c in checks.values()) else 'fail'}
 budget.json(out/'thermal-validation.json',report);print(json.dumps({k:v for k,v in report.items() if k!='source_hashes'}));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
