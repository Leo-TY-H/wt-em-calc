"""End-batch original current INS/noise checks; no gameplay outcome fitting."""
import hashlib,json,os,random,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from ir_world_inertial_oracle import IrInertialOracle
from validate import wsl
def corpus():
 rng=random.Random(0x26106914550b4f0)
 for n in range(256):
  f=bytearray([0x5a]*604)
  def put(at,fmt,*v):struct.pack_into('<'+fmt,f,at,*v)
  put(0,'f',(0.,.001,2.,-.3)[n%4]);f[4]=n%3;f[5]=(n//3)%3;put(8,'Ii',(n//9)%3,(n//27)%4);f[16]=(n//5)%3
  f[20]=n%3;point=[rng.uniform(-3000,3000) for _ in range(3)];velocity=[rng.uniform(-500,500) for _ in range(3)];offset=[rng.uniform(-50,50) for _ in range(3)]
  put(24,'9f',*point,*velocity,*offset);f[60]=n%4
  origin=[rng.uniform(-3000,3000) for _ in range(3)];q=((0.,0.,0.,1.),(.1,.2,.3,.9),(0.,1.,0.,0.),(-.5,.5,-.5,.5))[n%4]
  if n%11==0:
   offset=[0.,0.,0.];point=origin[:];put(24,'9f',*point,*velocity,*offset)
  put(64,'10f',*[rng.uniform(-500,500) for _ in range(3)],*q,*[rng.uniform(-200,200) for _ in range(3)])
  put(104,'16f',*origin,*q,*[rng.uniform(-300,300) for _ in range(3)],*[rng.uniform(-1,1) for _ in range(6)])
  put(168,'I',n%8);put(172,'2f',rng.choice([0.,10.,1000.]),rng.uniform(-500,500));put(180,'6f',*[rng.uniform(-3000,3000) for _ in range(3)],*[rng.uniform(-500,500) for _ in range(3)])
  put(204,'iiI3fI',rng.choice([-1,0,1,3]),rng.choice([-1,0,1,3]),(0,1,15,255,0xffffffff)[n%5],rng.uniform(-5,50),(0.,1/48.,-.02,.1)[(n//8)%4],(.0,.1,1.)[n%3],(0x42c5ffb1,0,0xffffffff)[n%3])
  put(232,'5f',*[rng.uniform(-2,2) for _ in range(5)]);put(252,'I',n%5)
  for j in range(4):
   r=256+j*80;put(r,'I',(n+j)%9);f[r+2]=(n+j)%3;put(r+4,'3f',*[rng.uniform(-3000,3000) for _ in range(3)]);f[r+0x10]=(n+j)%3
   put(r+0x14,'f',rng.uniform(-5,50));put(r+0x18,'3f',*[rng.uniform(-3000,3000) for _ in range(3)]);put(r+0x34,'3f',*[rng.uniform(-200,200) for _ in range(3)]);f[r+0x48]=(n+j)%3;f[r+0x4a]=(n+j)%4
  provider_origin=origin if n%2 else [rng.uniform(-3000,3000) for _ in range(3)]
  put(576,'7f',*provider_origin,*[rng.uniform(-300,300) for _ in range(3)],(0.,.1,1.,10.,-1.)[n%5]);yield bytes(f)
def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);out=ROOT/'outputs/seeker-cm';src=ROOT/'fm-port/seeker-cm';tool=ref.parent/'tools';_,Budget=references(ref)
 plan=json.loads((out/'connected-mechanisms-plan.json').read_text());ledger=json.loads((out/'.benchmark-output.json').read_text())
 if ledger['total_limit']!=plan['ceiling_bytes']:raise ValueError('Root must restore retained-work ceiling before tests')
 budget=Budget(out,'ir-world-inertial-validation',limits={'summary':plan['summary_per_run'],'diagnostic':plan['diagnostic_per_run'],'total':plan['ceiling_bytes']},reason=plan['purpose']);oracle=IrInertialOracle(ref,binary)
 inputs={'ir-world-noise':bytearray(),'ir-world-inertial':bytearray()};expected={k:bytearray() for k in inputs}
 for seed in (0x42c5ffb1,0,0xffffffff):inputs['ir-world-noise'].extend(struct.pack('<I',seed));expected['ir-world-noise'].extend(oracle.initialize_noise(seed))
 for f in corpus():inputs['ir-world-inertial'].extend(f);expected['ir-world-inertial'].extend(oracle.evaluate_inertial(f))
 for prefix in inputs:
  for suffix,data in (('fixtures',inputs[prefix]),('expected',expected[prefix])):
   if not budget.write(out/(prefix+'-'+suffix+'.bin'),lambda f,d=data:f.write(d),kind='diagnostic'):raise ValueError('Required inertial evidence missing')
 flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno'];checks={}
 def run(label,args,env=None):
  result=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':result.returncode,'stdout':result.stdout[-8000:],'stderr':result.stderr[-4000:]};return result.returncode==0
 for prefix,driver,insize,outsize in (('ir-world-noise','ir_world_noise_driver.cpp',4,14392),('ir-world-inertial','ir_world_inertial_driver.cpp',604,104)):
  if run(prefix+'_native_build',['wsl.exe','--exec','g++',*flags,wsl(src/'tools'/driver),'-o',wsl(out/(prefix+'-native'))]):run(prefix+'_native',['wsl.exe','--exec',wsl(out/(prefix+'-native')),wsl(out/(prefix+'-fixtures.bin')),wsl(out/(prefix+'-expected.bin'))])
  if run(prefix+'_wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools'/driver),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/(prefix+'.wasm'))]):
   env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run(prefix+'_wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),prefix,str(insize),str(outsize),str(tool/'live-browser/node_modules/playwright')],env)
 report={'cases':256,'noise_initializations':3,'checks':checks,'pilot_bytes':708,'corpus_bytes':sum(len(v) for v in inputs.values())+sum(len(v) for v in expected.values()),'original_code_sha256':oracle.hashes,
  'scope':'Complete current projection/update and four-table fixed-seed initializer. Explicit provider rows/geometry/properties/lag limit; original atan2 instructions. Native startup thread FP mode propagation and live designation production remain separate.',
  'input_sha256':{k:hashlib.sha256(v).hexdigest() for k,v in inputs.items()},'answer_sha256':{k:hashlib.sha256(v).hexdigest() for k,v in expected.items()},
  'sources':{str(p.relative_to(ROOT)):sha(p) for p in (src/'ir_world_inertial.h',src/'seeker_filter.h',src/'tools/ir_world_noise_driver.cpp',src/'tools/ir_world_inertial_driver.cpp',src/'tools/ir_world_inertial_oracle.py',Path(__file__))},
  'status':'pass' if len(checks)==8 and all(r['code']==0 for r in checks.values()) else 'fail'}
 budget.json(out/'ir-world-inertial-validation.json',report);print(json.dumps({'status':report['status'],'cases':report['cases'],'noise_initializations':3,'checks':checks}));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
