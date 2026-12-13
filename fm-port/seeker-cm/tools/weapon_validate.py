"""Targeted current-binary checks for newly ported weapon state boundaries."""
import hashlib,json,os,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from weapon_oracle import WeaponOracle
from validate import wsl

def corpus():
 tick=struct.unpack('<f',struct.pack('<f',1/48))[0];bits=struct.unpack('<I',struct.pack('<f',tick))[0]
 for n in range(384):
  f=bytearray(160);struct.pack_into('<I',f,0,1)
  now=(0.,tick,struct.unpack('<f',struct.pack('<I',bits-1))[0],struct.unpack('<f',struct.pack('<I',bits+1))[0],10.1,-.1,65536.,1.e10)[n%8]
  struct.pack_into('<11f',f,4,now,(.5,1.,2.)[n%3],.01,0.,(0.,.05,.5)[(n//3)%3],48. if (n//3)%2 else -1.,50.,56.,1.25,(tick,.04,.1)[n%3],.75)
  values=(n%7!=0,(0,0x8000,1,0x8001)[(n//7)%4],(0,1,2047,65535)[n%4],(0,1,127,0xffffffff)[(n//4)%4],0x12345678+n,
   (n//2)%2,n%4,(0,1,7,8,9,65535)[(n//24)%6],(0,1,2,8,9,10)[(n//4)%6],(n//56)%3,(n//28)%2,(n//3)%2,n%3==1,n%3==2,
   (n//5)%2,(-1,0,1,2,3)[n%5],(0,1,3)[n%3],(-1,0,12,32767)[n%4])
  for j,v in enumerate(values):struct.pack_into('<I',f,4+44+j*4,int(v)&0xffffffff)
  for j in range(10):struct.pack_into('<f',f,4+116+j*4,(-1.,0.,.01,.02,.125)[(n+j)%5])
  yield bytes(f)
 for n in range(256):
  f=bytearray(160);struct.pack_into('<I',f,0,2);count=n%5
  values=(n%13==0,n%3,(n//3)%3,0x100 if (n//9)%2 else 0,(0,1,0x8000,0x8001)[(n//18)%4],(n//72)%3-1,(n//12)%2,(n//24)%2,
   (-32768,-1,0,1,15,32767)[n%6],count,n%max(1,count),bool(count) and n%2,*( (-1,0,12,2147483647)[(n+j)%4] for j in range(4)))
  for j,v in enumerate(values):struct.pack_into('<I',f,4+j*4,int(v)&0xffffffff)
  yield bytes(f)
 for n in range(256):
  f=bytearray(160);struct.pack_into('<I',f,0,3);struct.pack_into('<f',f,4,(0.,.01,123.5,-1.)[n%4])
  struct.pack_into('<3I2f',f,8,(0,1,2,127,128,255,256,257)[n%8],(0,1,65534,65535)[(n//8)%4],(-128,-1,0,1,2,15,126,127)[(n//32)%8]&0xffffffff,12.,-7.)
  yield bytes(f)
 for n in range(256):
  f=bytearray(160);struct.pack_into('<I',f,0,4)
  values=((-2,-1,0,1,2,5,17,2147483647)[n%8],(-1,0,13,127,2147483647)[n%5],90,n%3,(1,2,3,5)[(n//8)%4],n%3,
   (0,1,2,3,255,2147483647)[(n//3)%6],(n//8)%3,0x100 if (n//24)%2 else 0,(0,1,0x8000,0x8001)[(n//6)%4],(n//12)%3-1,(n//4)%2,(n//16)%2)
  for j,v in enumerate(values):struct.pack_into('<I',f,4+j*4,v&0xffffffff)
  yield bytes(f)
 for n in range(96):
  f=bytearray(160);struct.pack_into('<I2f2If',f,0,5,(0.,tick,1.,100.125,65536.,1.e10)[n%6],(tick,.0416666679084301,.01)[(n//6)%3],(0,1,2047,65535)[(n//18)%4],n%16,(-1.,0.,.25,.5,1.,2.)[n%6]);yield bytes(f)

def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);tool=ref.parent/'tools';out=ROOT/'outputs/seeker-cm';src=ROOT/'fm-port/seeker-cm'
 _,Budget=references(ref);budget=Budget(out,'weapon-state-validation');oracle=WeaponOracle(ref,binary)
 fixtures=bytearray();answers=bytearray();counts={};events={}
 for f in corpus():
  result=oracle.evaluate_weapon(f);answers.extend(result);fixtures.extend(f);kind=struct.unpack_from('<I',f)[0];counts[str(kind)]=counts.get(str(kind),0)+1
  if kind==1:
   key=''.join(map(str,oracle.events));events[key]=events.get(key,0)+1
  if len(fixtures)+len(answers)>1000000:raise ValueError('Targeted weapon corpus ceiling')
 for name,data in [('weapon-fixtures.bin',fixtures),('weapon-expected.bin',answers)]:
  if not budget.write(out/name,lambda f,d=data:f.write(d),kind='diagnostic'):raise ValueError('Required weapon evidence missing')
 flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno'];checks={}
 def run(label,args,env=None):
  r=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':r.returncode,'stdout':r.stdout[-4000:],'stderr':r.stderr[-4000:]};return r.returncode==0
 if run('native_build',['wsl.exe','--exec','g++',*flags,wsl(src/'tools/weapon_driver.cpp'),'-o',wsl(out/'weapon-native')]):run('native',['wsl.exe','--exec',wsl(out/'weapon-native'),wsl(out/'weapon-fixtures.bin'),wsl(out/'weapon-expected.bin')])
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/weapon_driver.cpp'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/'weapon.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),'weapon','160','64',str(tool/'live-browser/node_modules/playwright')],env)
 report={'cases':sum(counts.values()),'case_kinds':counts,'service_order_counts':events,'checks':checks,'scope':'Current available-round leaf and complete numeric shot-interval routine; shot-completion and group-decrement slices; aircraft per-update/per-weapon seed/gate construction including independence from previous weapon seed mutations. Explicit owner/damage/world services; positive cartridge size, finite numeric inputs, native Boolean flag705. Parent firing eligibility/creation and later group switching excluded.',
  'original_code_sha256':oracle.hashes,'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),
  'sources':{str(p.relative_to(ROOT)):sha(p) for p in (src/'countermeasure_weapon.h',src/'weapon_random.h',src/'countermeasure_inventory.h',src/'tools/weapon_driver.cpp',src/'tools/weapon_oracle.py',Path(__file__))},
  'status':'pass' if len(checks)==4 and all(c['code']==0 for c in checks.values()) else 'fail'}
 budget.json(out/'weapon-validation.json',report);print(json.dumps({'cases':report['cases'],'case_kinds':counts,'status':report['status'],'service_order_counts':events,'checks':{k:{'code':v['code'],'stdout':v['stdout'],'stderr':v['stderr']} for k,v in checks.items()}}));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
