import hashlib,json,os,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from inventory_oracle import InventoryOracle
from validate import wsl

def corpus():
 above=struct.unpack('<f',struct.pack('<I',struct.unpack('<I',struct.pack('<f',.001))[0]+1))[0]
 for n in range(8192):
  f=bytearray(652);struct.pack_into('<I',f,0,(n//2)%5)
  for i in range(4):
   a=4+i*160
   values=((n+i)%13!=0,(n+i)%7!=0,(n+i)%11==0,(n//5+i)%3,(n//15+i)%3,
    0x100 if (n//16+i)%2 else 0,(0,1,0x8000,0x8001)[(n//30+i)%4],(n//360+i)%2,(n//720+i)%2,(n//120+i)%3,
    (-1,0,1,3,17,32767)[(n//1440+i)%6],(n//3+i)%5)
   struct.pack_into('<9I2iI',f,a,*values)
   for j in range(4):
    index=i*4+j;g=a+48+j*28
    struct.pack_into('<3i2IfI',f,g,(0,1,2,3,10,127)[(n+j+i)%6],(n+i+j)%4,(n//4+i+j)%4,
      (n+index)%7!=0,(n//7+index)%3,(0.,.001,above,.2)[(n//21+index)%4],(1,9)[(n+index)%2])
  struct.pack_into('<2i',f,644,(n//8)%5,(-100,-1,0,1,2,3,17,2147483647)[n%8]);yield bytes(f)

def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);tool=ref.parent/'tools';out=ROOT/'outputs/seeker-cm'
 _,Budget=references(ref);budget=Budget(out,'countermeasure-inventory-validation');oracle=InventoryOracle(ref,binary)
 fixtures=bytearray();answers=bytearray();n=0;damage=0
 for f in corpus():
  answers.extend(oracle.evaluate_inventory(f));fixtures.extend(f);n+=1;damage+=oracle.damage_calls
  if n==64 and (len(fixtures)+len(answers))*128>25000000:raise ValueError('Pilot exceeds budget')
  if n%1024==0:print(json.dumps({'original_cases':n}),flush=True)
 for name,data in [('inventory-fixtures.bin',fixtures),('inventory-expected.bin',answers)]:budget.write(out/name,lambda f,d=data:f.write(d),kind='diagnostic')
 src=ROOT/'fm-port/seeker-cm';flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno'];checks={}
 def run(label,args,env=None):
  r=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':r.returncode,'stdout':r.stdout[-4000:],'stderr':r.stderr[-4000:]};return r.returncode==0
 if run('native_build',['wsl.exe','--','g++',*flags,wsl(src/'tools/inventory_driver.cpp'),'-o',wsl(out/'inventory-native')]):run('native',['wsl.exe','--',wsl(out/'inventory-native'),wsl(out/'inventory-fixtures.bin'),wsl(out/'inventory-expected.bin')])
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/inventory_driver.cpp'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/'inventory.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),'inventory','652','12',str(tool/'live-browser/node_modules/playwright')],env)
 report={'cases':n,'damage_queries':damage,'checks':checks,
  'scope':'Complete 14147cfb0 counting and 141c62180 mode setter; native integer division; typed native class/damage/resource inputs; valid inventory arithmetic domain',
  'original_code_sha256':oracle.hashes,'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),
  'sources':{str(p.relative_to(ROOT)):sha(p) for p in (src/'countermeasure_inventory.h',src/'tools/inventory_driver.cpp',src/'tools/inventory_oracle.py',Path(__file__))},
  'status':'pass' if len(checks)==4 and all(c['code']==0 for c in checks.values()) else 'fail'}
 budget.json(out/'inventory-validation.json',report);print(json.dumps(report));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
