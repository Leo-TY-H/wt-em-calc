"""Targeted original-instruction checks for weapon dispersion and scalar sine."""
import hashlib,json,os,random,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from dispersion_oracle import DispersionOracle
from validate import wsl

def corpus():
 values=[0.,-0.]
 for value in (.0001220703125,.0078125,.7853981633974483,1.5707963267948966,3.141592653589793,4.71238898038469,6.283185307179586,8.):
  bits=struct.unpack('<I',struct.pack('<f',value))[0]
  for offset in (-1,0,1):
   v=struct.unpack('<f',struct.pack('<I',bits+offset))[0]
   if v<=8.:values.extend((v,-v))
 rng=random.Random(0x26106937d95c0);values.extend(rng.uniform(-8,8) for _ in range(96))
 for dispatch in (0,1):
  for value in values:
   f=bytearray(104);struct.pack_into('<3If',f,0,0,dispatch,0x12345678,value);yield bytes(f)
 inverse=pow(0x41c64e6d,-1,1<<32)
 frames=((1.,0.,0.,0.,1.,0.,0.,0.,1.,0.,0.,0.),(0.,1.,0.,-1.,0.,0.,0.,0.,1.,3.,4.,5.),
  (0.,-1.,0.,1.,0.,0.,0.,0.,1.,0.,0.,0.),(1.,0.,0.,0.,0.,1.,0.,-1.,0.,0.,0.,0.),
  (2.,.3,-.4,-.2,.9,.5,.1,-.2,1.2,0.,0.,0.),(0.,)*12)
 for index in range(256):
  for fraction in (0,127):
   desired=(index<<23)|(fraction<<16)|((index*173+19)&0xffff);seed=((desired-0x62cb61fe)*inverse)&0xffffffff
   for dispatch in (0,1):
    f=bytearray(104);struct.pack_into('<3I',f,0,1,dispatch,seed)
    props=((0.,1.,1.2)[index%3],(1.,.5,1.3)[(index//3)%3],(1.,.75,.9)[(index//9)%3],0. if index%2 else .01,0. if index%3 else -.02,
     (.1,1.,10.)[index%3],(-1.,0.,.2)[(index//3)%3],(0.,-1.,.2,5.)[(index//9)%4],(0.,-1.,.25,10.)[(index//36)%4])
    struct.pack_into('<22f',f,16,*props,*frames[index%len(frames)],(0.,-.2,.2,1.5)[index%4]);yield bytes(f)

def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);tool=ref.parent/'tools';out=ROOT/'outputs/seeker-cm';src=ROOT/'fm-port/seeker-cm'
 _,Budget=references(ref);budget=Budget(out,'weapon-dispersion-validation');oracle=DispersionOracle(ref,binary)
 fixtures=bytearray();answers=bytearray();counts={};indices=set()
 try:
  for f in corpus():
   answer=oracle.evaluate_dispersion(f);fixtures.extend(f);answers.extend(answer);kind=struct.unpack_from('<I',f)[0];counts[str(kind)]=counts.get(str(kind),0)+1
   if kind==1:indices.add((struct.unpack_from('<I',answer,4)[0]>>23)&255)
   if len(fixtures)+len(answers)>1000000:raise ValueError('Dispersion corpus ceiling')
 finally:oracle.math.close()
 if len(indices)!=256:raise ValueError('Dispersion table coverage')
 for name,data in [('dispersion-fixtures.bin',fixtures),('dispersion-expected.bin',answers)]:
  if not budget.write(out/name,lambda f,d=data:f.write(d),kind='diagnostic'):raise ValueError('Required dispersion evidence missing')
 flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno'];checks={}
 def run(label,args,env=None):
  r=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':r.returncode,'stdout':r.stdout[-4000:],'stderr':r.stderr[-4000:]};return r.returncode==0
 if run('native_build',['wsl.exe','--exec','g++',*flags,wsl(src/'tools/dispersion_driver.cpp'),'-o',wsl(out/'dispersion-native')]):run('native',['wsl.exe','--exec',wsl(out/'dispersion-native'),wsl(out/'dispersion-fixtures.bin'),wsl(out/'dispersion-expected.bin')])
 lib=tool/'emsdk/upstream/emscripten/cache/sysroot/lib/wasm32-emscripten'
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/dispersion_driver.cpp'),str(lib/'libc.a'),str(lib/'libcompiler_rt.a'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/'dispersion.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),'dispersion','104','20',str(tool/'live-browser/node_modules/playwright')],env)
 report={'cases':sum(counts.values()),'case_kinds':counts,'table_rows':len(indices),'table_sha256':hashlib.sha256(oracle.table).hexdigest(),'checks':checks,'scope':'Complete numeric weapon-dispersion helper and scalar sine for finite |argument|<=8; original 256-row table, seed update, SSE/AVX dispatch and native asin. FP-status service is supplied; world/crew construction and release parent remain separate.',
  'fp_status_calls':oracle.flags,'resolved_harness_failures':[{'case':288,'cause':'Missing original asin FP-status service 146c2e810 on the first zero-inclination dispersion fixture','fix':'Supply and count the same 0x20 status service already used by the finite-response oracle; original asin numeric instructions remain unchanged'}],
  'original_code_sha256':oracle.hashes,'scalar_code_sha256':oracle.math.scalar_hashes,'scalar_calls':oracle.math.scalar_calls,'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),
  'sources':{str(p.relative_to(ROOT)):sha(p) for p in (src/'weapon_dispersion.h',src/'release_math.h',src/'dispersion_table.h',src/'response_math.h',src/'tools/dispersion_driver.cpp',src/'tools/dispersion_oracle.py',src/'tools/generate_dispersion_table.py',src/'tools/native_power_windows.py',Path(__file__))},
  'status':'pass' if len(checks)==4 and all(c['code']==0 for c in checks.values()) else 'fail'}
 budget.json(out/'dispersion-validation.json',report);print(json.dumps({'cases':report['cases'],'case_kinds':counts,'status':report['status'],'checks':{k:{'code':v['code'],'stdout':v['stdout'],'stderr':v['stderr']} for k,v in checks.items()}}));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
