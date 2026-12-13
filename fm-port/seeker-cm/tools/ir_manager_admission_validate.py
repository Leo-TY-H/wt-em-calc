"""End-batch native launch admission with every current full-property packet."""
import hashlib,json,math,os,random,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from ir_manager_admission_oracle import IrAdmissionOracle
from validate import wsl
def corpus(out):
 metadata=json.loads((out/'ir-flight-properties.json').read_text());packets=(out/'ir-flight-properties.bin').read_bytes()
 if hashlib.sha256(packets).hexdigest()!=metadata['packet_sha256'] or metadata['failures']:raise ValueError('Current complete IR property evidence required')
 rng=random.Random(0x261069145509e60);fixtures=[]
 for asset in metadata['profiles']:
  for variant in asset['variants']:
   f=bytearray(1024);regions=variant['regions'];p=regions[0];f[:288]=packets[p['offset']:p['offset']+288]
   for index,offset,size in ((1,436,48),(2,484,432)):
    row=regions[index]
    if row['bytes']>size:raise ValueError('Current launch-table fixture extent changed')
    f[offset:offset+row['bytes']]=packets[row['offset']:row['offset']+row['bytes']]
   struct.pack_into('<2I',f,916,regions[1]['count'],regions[2]['count']);struct.pack_into('<I',f,952,variant['dispatch']);fixtures.append(f)
 for n in range(256):
  f=bytearray(fixtures[n%len(fixtures)]);struct.pack_into('<I',f,0x38,n%3);f[0x80]=(n//3)%3;f[0x81]=(n//7)%3;f[0x105]=(n//9)%3;f[0x106]=n&255;struct.pack_into('<I',f,952,n%2);fixtures.append(f)
 angles=(-0.,1e-12,-1e-8,1e-5,.0002,.1,.7853981852531433,1.570796251296997,-1.570796251296997,1000.,-1000.)
 for n,f in enumerate(fixtures):
  q=[rng.uniform(-1.,1.) for _ in range(4)];norm=math.sqrt(sum(v*v for v in q));q=[v/norm for v in q]
  height=(-200.,0.,5000.,18300.,25000.)[n%5];struct.pack_into('<14f',f,288,10.,height,30.,*q,500.,2.,1.,0.,0.,0.,10.)
  direction=[rng.uniform(-1.,1.) for _ in range(3)];norm=math.sqrt(sum(v*v for v in direction));direction=[v/norm for v in direction]
  struct.pack_into('<3f',f,344+0x10,*direction);f[344+0x28]=(n//3)%2;f[344+0x34]=(n//5)%2
  struct.pack_into('<2f',f,344+0x2c,5000.,-100.);struct.pack_into('<f',f,344+0x38,200.)
  struct.pack_into('<2fI',f,924,18300.,288.1600036621094,n%3)
  struct.pack_into('<4f',f,960,height,500.,.75,(-.5,0.,.5,1.5)[n%4]);struct.pack_into('<3f',f,976,angles[n%len(angles)],(.1,1.,3.1415927410125732)[n%3],(.1,.7,1.5707963705062866)[(n//3)%3]);yield bytes(f)
def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);out=ROOT/'outputs/seeker-cm';src=ROOT/'fm-port/seeker-cm';tool=ref.parent/'tools';_,Budget=references(ref)
 plan=json.loads((out/'connected-mechanisms-plan.json').read_text());ledger=json.loads((out/'.benchmark-output.json').read_text())
 if ledger['total_limit']!=plan['ceiling_bytes']:raise ValueError('Wait for root to restore retained ceiling')
 budget=Budget(out,'ir-manager-admission-validation',limits={'summary':plan['summary_per_run'],'diagnostic':plan['diagnostic_per_run'],'total':plan['ceiling_bytes']},reason=plan['purpose'])
 oracle=IrAdmissionOracle(ref,binary);fixtures=bytearray();answers=bytearray()
 try:
  for fixture in corpus(out):
   answers.extend(oracle.evaluate(fixture));fixtures.extend(fixture)
   if len(fixtures)+len(answers)>2000000:raise ValueError('Admission corpus ceiling')
 finally:oracle.math.close()
 prefix='ir-manager-admission'
 for suffix,data in [('fixtures.bin',fixtures),('expected.bin',answers)]:
  if not budget.write(out/(prefix+'-'+suffix),lambda f,d=data:f.write(d),kind='diagnostic'):raise ValueError('Admission evidence missing')
 checks={};flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno']
 def run(label,args,env=None):
  p=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':p.returncode,'stdout':p.stdout[-6000:],'stderr':p.stderr[-4000:]};return p.returncode==0
 if run('native_build',['wsl.exe','--exec','g++',*flags,wsl(src/'tools/ir_manager_admission_driver.cpp'),'-o',wsl(out/(prefix+'-native'))]):run('native',['wsl.exe','--exec',wsl(out/(prefix+'-native')),wsl(out/(prefix+'-fixtures.bin')),wsl(out/(prefix+'-expected.bin'))])
 lib=tool/'emsdk/upstream/emscripten/cache/sysroot/lib/wasm32-emscripten'
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/ir_manager_admission_driver.cpp'),str(lib/'libc.a'),str(lib/'libcompiler_rt.a'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/(prefix+'.wasm'))]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),prefix,'1024','88',str(tool/'live-browser/node_modules/playwright')],env)
 report={'cases':len(fixtures)//1024,'checks':checks,'pilot_bytes':1112,'corpus_bytes':len(fixtures)+len(answers),'original_code_sha256':oracle.hashes,'scalar_math_sha256':oracle.math.scalar_hashes,
  'scope':'All338 current parent variants plus256 edges: actual launch tables andIR envelope, angular gate andnative finite scalar branches. Final phase/weapon-release gate is statically traced separately; this corpus does not claim validation of upstream bay/user-input gates.',
  'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),'property_metadata_sha256':sha(out/'ir-flight-properties.json'),
  'sources':{str(p.relative_to(ROOT)):sha(p) for p in (src/'ir_manager_admission.h',src/'ir_manager_angular_math.h',src/'tools/ir_manager_admission_driver.cpp',src/'tools/ir_manager_admission_oracle.py',Path(__file__))},
  'status':'pass' if len(checks)==4 and all(v['code']==0 for v in checks.values()) else 'fail'}
 budget.json(out/(prefix+'-validation.json'),report);print(json.dumps({'status':report['status'],'cases':report['cases'],'checks':checks}));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
