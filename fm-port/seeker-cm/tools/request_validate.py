"""Bounded current executable comparisons for admission and inline request queue."""
import gzip,hashlib,json,os,random,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from request_oracle import RequestOracle
from validate import wsl

def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);out=ROOT/'outputs/seeker-cm';src=ROOT/'fm-port/seeker-cm';tool=ref.parent/'tools'
 _,Budget=references(ref);budget=Budget(out,'request-validation');oracle=RequestOracle(ref,binary)
 fixtures=bytearray();answers=bytearray();rng=random.Random(0x26106913e18f0)
 def add(words):
  f=struct.pack('<64I',*(v&0xffffffff for v in words));result=oracle.evaluate_request(f)
  if len(result)!=128:raise ValueError('Request output size')
  fixtures.extend(f);answers.extend(result)
 def bits(v):return struct.unpack('<I',struct.pack('<f',v))[0]
 def base():
  w=[0]*64;w[1]=1;w[7]=1;w[8]=255;w[17]=1;w[15]=1;w[16]=1
  for j,v in ((18,2.),(19,.25),(20,.01),(25,.01),(26,1/48),(27,3.),(28,-1.),(30,-1.),(42,1.),(43,.5),(44,.25),(45,.5)):w[j]=bits(v)
  w[21]=1;w[22]=2;w[23]=60;w[24]=30;w[29]=5;w[31]=0x8001;w[33]=1;w[47]=7
  return w
 # A single representative numerical case precedes the full bounded corpus.
 add(base());pilot_bytes=len(fixtures)+len(answers)
 # One-field branch and byte boundaries, plus several native non-Boolean flags.
 choices={1:[0,1,2],2:[0,1],3:[0,1],4:[0,1,2],5:[0,1,2],6:[0,1],7:[0,1,2],
  8:[0,1,128,255],9:[0,1,7,8,31,32,255],10:[0,1,2,255],11:[0,1,127,128,255],12:[0,1],13:[0,1,2],14:[0,1],
  21:[0,1,2,3],22:[0,1,6,127,128,255,256,-1],23:[-1,0,1,60],24:[-1,0,1,30],29:[1,3,5,9,13],31:[0,0x8001,0x18020],
  32:[0,1,2],33:[0,1,2],34:[0,1,2],35:[0,1],36:[0,1],37:[0,1],38:[0,3],39:[0,1],40:[0,1],41:[0,1],46:[0,1,2,3],47:[0,1,2,3,7]}
 for key,values in choices.items():
  for v in values:w=base();w[key]=v;add(w)
 special=[0.,-0.,-1.,1.,2.,3.,float('inf'),-float('inf'),float('nan')]
 for key in (18,19,20,25,26,27,28,30,42,43,44,45):
  for v in special:w=base();w[key]=bits(v);add(w)
 for n in range(1536):
  w=base()
  # Keep common-path states frequent, while varying interacting blockers.
  for key in (1,2,3,4,5,6,7,8,9,10,11,12,13,14,21,22,23,24,29,31,32,33,34,35,36,37,38,39,40,41,46,47):
   if rng.randrange(5)==0:w[key]=rng.choice(choices[key])
  w[22]=rng.choice(choices[22]);w[11]=rng.choice(choices[11]);w[10]=rng.choice([0,0,0,1,2])
  if n%4==0:
   w[21]=2;w[31]=0x18020;w[39]=1;w[40]=rng.randrange(2);w[41]=rng.randrange(2)
  if n%5==0:w[28]=bits(rng.choice([.25,4.,48.,-1.]));w[19]=bits(rng.choice([0.,.5,1.,1.5]));w[26]=bits(rng.choice([0.,1/48,.5]))
  if n%7==0:w[29]|=2;w[30]=bits(rng.choice(special))
  for key in (18,25,27,42,43,44,45):
   if rng.randrange(4)==0:w[key]=bits(rng.choice(special))
  add(w)
 admission_cases=len(fixtures)//256
 for count in range(7):
  for requested in range(7):
   for pending in (0,1,6,127,128,255):
    w=[0]*64;w[0]=1;w[1]=count;w[2]=3;w[3]=pending;w[4]=pending;w[10]=requested
    w[5]=0xdeadbeef;w[6]=0x1234;w[8]=0x03020100;w[9]=0x0504;add(w)
 # All records remain compact and count-independent assets are not duplicated.
 for name,data in [('request-fixtures.bin',fixtures),('request-expected.bin',answers)]:
  if not budget.write(out/name,lambda f,d=data:f.write(d),kind='diagnostic'):raise ValueError('Request evidence missing')
 assets=json.loads((out/'installed-assets.json').read_text());catalogue=json.loads(gzip.decompress((out/'cm-catalogue.json.gz').read_bytes()));key_rows=[]
 for name in catalogue['launchers']:
  info=assets['assets'][name];raw=gzip.decompress((out/info['path']).read_bytes())
  if hashlib.sha256(raw).hexdigest()!=info['sha256']:raise ValueError('Launcher hash changed')
  doc=json.loads(raw);key_rows.append({'asset':name,'sha256':info['sha256'],'root_shootingCharge':doc.get('shootingCharge'),'root_key_present':'shootingCharge' in doc})
 flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno'];checks={}
 def run(label,args,env=None):
  r=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':r.returncode,'stdout':r.stdout[-6000:],'stderr':r.stderr[-4000:]};return r.returncode==0
 if run('native_build',['wsl.exe','--exec','g++',*flags,wsl(src/'tools/request_driver.cpp'),'-o',wsl(out/'request-native')]):run('native',['wsl.exe','--exec',wsl(out/'request-native'),wsl(out/'request-fixtures.bin'),wsl(out/'request-expected.bin')])
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/request_driver.cpp'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/'request.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),'request','256','128',str(tool/'live-browser/node_modules/playwright')],env)
 report={'cases':len(fixtures)//256,'admission_cases':admission_cases,'queue_cases':len(fixtures)//256-admission_cases,'checks':checks,
  'pilot_bytes':pilot_bytes,'corpus_bytes':len(fixtures)+len(answers),'original_code_sha256':oracle.hashes,
  'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),
  'shootingCharge_loader':{'key_address':'147867059','load':'1413f7438','store':'1413f743d','default_bits':'bf800000','launchers':key_rows},
  'scope':'Admission control/state and inline queue. Explicit damage/owner/metric services; list operations and notifications recorded as service calls. Charge attachment/visual block 1413e1cfa..1413e1e02 supplied, surrounding numerical charge executes. Queue admission is supplied separately. No complete dispenser/world claim.',
  'sources':{str(p.relative_to(ROOT)):sha(p) for p in (src/'weapon_request.h',src/'tools/request_driver.cpp',src/'tools/request_oracle.py',Path(__file__))},
  'status':'pass' if len(checks)==4 and all(v['code']==0 for v in checks.values()) else 'fail'}
 budget.json(out/'request-validation.json',report);print(json.dumps({'status':report['status'],'cases':report['cases'],'checks':{k:{'code':v['code'],'stdout':v['stdout'],'stderr':v['stderr']} for k,v in checks.items()}}));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
