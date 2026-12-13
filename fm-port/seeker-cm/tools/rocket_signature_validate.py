"""Current connected Rocket/motor/common-signature comparison, bounded corpus."""
import hashlib,json,os,random,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from rocket_signature_oracle import RocketSignatureOracle
from corpus import cases
from validate import wsl

def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);out=ROOT/'outputs/seeker-cm';src=ROOT/'fm-port/seeker-cm';tool=ref.parent/'tools'
 _,Budget=references(ref);budget=Budget(out,'rocket-signature-validation');oracle=RocketSignatureOracle(ref,binary)
 fixtures=bytearray();answers=bytearray();rng=random.Random(0x2610691414158e0);counts={'motor':0,'current_cm_signature_packets':0,'synthetic_signature':0,'current_cm_connected_packets':0}
 def add(f,kind):
  result=oracle.evaluate_rocket(bytes(f));fixtures.extend(f);answers.extend(result);counts[kind]+=1
 def motor_fixture(n):
  f=bytearray(1472);count=n%5;struct.pack_into('<I',f,36,count)
  for m in range(4):
   stages=(n//5+m)%5;start=rng.choice([0.,.1,1.]);struct.pack_into('<fII',f,56+104*m,start,0,stages)
   for j in range(4):struct.pack_into('<4fi',f,68+104*m+20*j,rng.choice([0.,1e-20,.1,1.,4.4]),rng.choice([0.,.1,1.,50.]),rng.uniform(0,.1),rng.choice([0.,1.,.5]),-1)
   clock=rng.choice([-1.,0.,.1,.5,1.,4.4,10.])
   if n%4==0:clock=start+sum(struct.unpack_from('<f',f,68+104*m+20*j)[0] for j in range(min(n%5,stages)))
   struct.pack_into('<f',f,40+4*m,clock)
  return f
 for n in range(256):add(motor_fixture(n),'motor')
 profile=json.loads((out/'cm-properties.json').read_text());packets=(out/'cm-properties.bin').read_bytes()
 if hashlib.sha256(packets).hexdigest()!=profile['packet_sha256']:raise ValueError('CM packet identity')
 ages=[-1.,-0.,0.,.05,.4,1.,4.,4.4,5.,12.,15.,20.]
 base_cases=list(cases())[:192]
 def fill_signature(f,p,q,n):
  q=bytearray(q);struct.pack_into('<I',f,0,1);age=ages[n%len(ages)];launch=0. if n%2 else 16.
  struct.pack_into('<6f',f,4,launch+age,launch,(0.,35.,75.)[n%3],(.0,.1,.5)[n%3],0.,1.)
  struct.pack_into('<I',f,20,(0,1,4,0x3ff,0x80000000)[n%5]);struct.pack_into('<f',f,24,(0.,1.,3.)[n%3])
  f[28:34]=bytes([n%2,(n//2)%2,(n//3)%3,(n//7)%2,(0,2,9,31,33)[n%5],n%3!=0])
  f[472:572]=q;f[572:1412]=p
  values=[rng.choice([0.,1.,10.,100.])]+[rng.uniform(-2.,2.) for _ in range(12)]
  struct.pack_into('<13f2I',f,1412,*values,rng.getrandbits(32),rng.getrandbits(32))
 for index,row in enumerate(profile['profiles']):
  p=packets[row['offset']:row['offset']+840]
  for j in range(12):
   n=index*12+j;f=motor_fixture(n);q=bytearray(base_cases[n%len(base_cases)][2]);struct.pack_into('<I',q,0,(1,3,4)[j%3]);struct.pack_into('<I',q,4,0x3ffff)
   fill_signature(f,p,q,n);add(f,'current_cm_signature_packets')
 for n,(_,p,q) in enumerate(base_cases):
  f=motor_fixture(n+576);q=bytearray(q);struct.pack_into('<I',q,0,n%8);p=bytearray(p);struct.pack_into('<I',p,0x338,(0,2,0x3ff)[n%3])
  fill_signature(f,p,q,n);add(f,'synthetic_signature')
 motor_meta=json.loads((out/'cm-motors.json').read_text());motor_packets=(out/'cm-motors.bin').read_bytes()
 if motor_meta['status']!='complete' or sha(out/'cm-motors.bin')!=motor_meta['packet_sha256']:raise ValueError('CM motor packets incomplete')
 motor_rows={(r['asset'],tuple(r['path'])):r for r in motor_meta['profiles']}
 for index,row in enumerate(profile['profiles']):
  mr=motor_rows[(row['asset'],tuple(row['path'][:-1]))];mp=motor_packets[mr['offset']:mr['offset']+496];p=packets[row['offset']:row['offset']+840]
  duration=struct.unpack_from('<f',mp,0x14)[0]
  times=[-1.,0.,1e-6,.5,duration*.5,duration,duration+1e-6,20.]
  for j,age in enumerate(times):
   n=index*8+j;f=bytearray(1472);q=bytearray(base_cases[n%len(base_cases)][2]);struct.pack_into('<I',q,0,4);struct.pack_into('<I',q,4,0x3ff)
   fill_signature(f,p,q,n);f[36:40]=mp[:4];f[56:472]=mp[8:424];struct.pack_into('<4f',f,40,age,age,age,age)
   settings=motor_meta['signature_settings'];f[20:24]=bytes.fromhex(settings['engine_mask']['bits']);f[24:28]=bytes.fromhex(settings['engine_multiplier']['bits']);f[16:20]=bytes.fromhex(settings['saclos_beacon_multiplier']['bits'])
   struct.pack_into('<2f',f,4,age,0.);add(f,'current_cm_connected_packets')
 # Compact records; input/output bytes are measured before retention.
 for name,data in [('rocket-signature-fixtures.bin',fixtures),('rocket-signature-expected.bin',answers)]:
  if not budget.write(out/name,lambda f,d=data:f.write(d),kind='diagnostic'):raise ValueError('Rocket signature evidence missing')
 flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno'];checks={}
 def run(label,args,env=None):
  r=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':r.returncode,'stdout':r.stdout[-8000:],'stderr':r.stderr[-4000:]};return r.returncode==0
 if run('native_build',['wsl.exe','--exec','g++',*flags,wsl(src/'tools/rocket_signature_driver.cpp'),wsl(src/'signature.cpp'),'-o',wsl(out/'rocket-signature-native')]):run('native',['wsl.exe','--exec',wsl(out/'rocket-signature-native'),wsl(out/'rocket-signature-fixtures.bin'),wsl(out/'rocket-signature-expected.bin')])
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/rocket_signature_driver.cpp'),str(src/'signature.cpp'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/'rocket-signature.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),'rocket-signature','1472','84',str(tool/'live-browser/node_modules/playwright')],env)
 report={'cases':len(fixtures)//1472,'case_types':counts,'corpus_bytes':len(fixtures)+len(answers),'pilot_bytes':1472+84,'checks':checks,
  'original_code_sha256':oracle.hashes,'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),
  'scope':'Connected current unguided Rocket wrapper -> motor signature wrapper -> original common provider and ordinary non-factor motor. Includes all 24 paired original-loader CM signature/motor packets at stage boundaries. Optional attached record and runtime global/flag inputs remain explicit. Thermal-disabled boundary; existing thermal suites separate.',
  'cm_motor_packets_sha256':motor_meta['packet_sha256'],'cm_signature_packets_sha256':profile['packet_sha256'],
  'sources':{str(p.relative_to(ROOT)):sha(p) for p in (src/'projectile_motor.h',src/'rocket_signature.h',src/'signature.h',src/'signature.cpp',src/'response_math.h',src/'tools/rocket_signature_driver.cpp',src/'tools/rocket_signature_oracle.py',Path(__file__))},
  'status':'pass' if len(checks)==4 and all(v['code']==0 for v in checks.values()) else 'fail'}
 budget.json(out/'rocket-signature-validation.json',report);print(json.dumps({'status':report['status'],'cases':report['cases'],'checks':{k:{'code':v['code'],'stdout':v['stdout'],'stderr':v['stderr']} for k,v in checks.items()}}));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
