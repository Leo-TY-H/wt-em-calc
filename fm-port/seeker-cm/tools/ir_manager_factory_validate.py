"""End-batch current constructor, command and flight-image comparison."""
import hashlib,json,os,random,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from ir_manager_factory_oracle import IrFactoryOracle
from validate import wsl
def corpus():
 rng=random.Random(0x26106914402a7f0);modes=(0,0x10,0x20,0x21,0x30,0x31,0x40,0x50,0x60)
 for n in range(256):
  f=bytearray(2200);struct.pack_into('<I',f,0x38,n%3);f[0x3c]=(n//3)%3;f[0x4d]=(n//5)%2;f[0x80]=(n//7)%2;f[0x81]=(n//9)%2;struct.pack_into('<f',f,0x28,2.)
  p=0x88;struct.pack_into('<I',f,p,4);struct.pack_into('<2f',f,p+0x30,.99,.14106736);struct.pack_into('<2H',f,p+0x7e,15,6);struct.pack_into('<9f',f,p+0x84,.8,.4854,.3,.15,-.1,2.,.85,.2,20.)
  struct.pack_into('<5f',f,0x244,.5,.6,.7,.8,(0.,.1,1.)[n%3])
  f[880:1776]=bytes(rng.getrandbits(8) for _ in range(896));struct.pack_into('<I',f,968,modes[(n//2)%9]);f[1152]=(n//3)%2
  f[1776:1792]=bytes(16);f[1776]=n%2;f[1778]=(n//2)%2;struct.pack_into('<3f',f,1780,5000.,2000.,30.)
  q=((0.,0.,0.,1.),(.1,.2,.3,.9))[(n//5)%2];struct.pack_into('<14f',f,1792,10.,2000.,30.,*q,500.,2.,1.,0.,0.,0.,10.)
  for j in range(4):
   o=1848+j*80;struct.pack_into('<I',f,o,j);f[o+2]=j%2;struct.pack_into('<3f',f,o+4,20.,2000.,30.);f[o+0x10]=(n+j)%3;struct.pack_into('<7f',f,o+0x14,10.,5000.,2100.,200.,1.,.1,.2);f[o+0x30]=(n+j)%2
   struct.pack_into('<3f',f,o+0x34,-20.,2.,3.);f[o+0x48]=j%2;f[o+0x49]=(n+j)%3;f[o+0x4a]=j;struct.pack_into('<I',f,o+0x4c,0xffffffff)
  struct.pack_into('<5I2f',f,2168,n%5,n%8,n%2,1<<(n%4),(n//4)%3,(.1,-1.,1.)[n%3],.5);f[2196]=(n//7)%3;f[2197]=n%3;yield bytes(f)
def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);out=ROOT/'outputs/seeker-cm';src=ROOT/'fm-port/seeker-cm';tool=ref.parent/'tools';_,Budget=references(ref)
 plan=json.loads((out/'connected-mechanisms-plan.json').read_text());ledger=json.loads((out/'.benchmark-output.json').read_text())
 if ledger['total_limit']!=plan['ceiling_bytes']:raise ValueError('Wait for root to restore retained ceiling')
 budget=Budget(out,'ir-manager-factory-validation',limits={'summary':plan['summary_per_run'],'diagnostic':plan['diagnostic_per_run'],'total':plan['ceiling_bytes']},reason=plan['purpose'])
 oracle=IrFactoryOracle(ref,binary);fixtures=bytearray();answers=bytearray()
 for fixture in corpus():
  result=oracle.evaluate_factory(fixture);fixtures.extend(fixture);answers.extend(result)
  if len(fixtures)+len(answers)>1000000:raise ValueError('Factory corpus ceiling')
 prefix='ir-manager-factory'
 for suffix,data in [('fixtures.bin',fixtures),('expected.bin',answers)]:
  if not budget.write(out/(prefix+'-'+suffix),lambda f,d=data:f.write(d),kind='diagnostic'):raise ValueError('Factory evidence missing')
 checks={};flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno']
 def run(label,args,env=None):
  p=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':p.returncode,'stdout':p.stdout[-6000:],'stderr':p.stderr[-4000:]};return p.returncode==0
 if run('native_build',['wsl.exe','--exec','g++',*flags,wsl(src/'tools/ir_manager_factory_driver.cpp'),'-o',wsl(out/(prefix+'-native'))]):run('native',['wsl.exe','--exec',wsl(out/(prefix+'-native')),wsl(out/(prefix+'-fixtures.bin')),wsl(out/(prefix+'-expected.bin'))])
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/ir_manager_factory_driver.cpp'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/(prefix+'.wasm'))]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),prefix,'2200','904',str(tool/'live-browser/node_modules/playwright')],env)
 report={'cases':len(fixtures)//2200,'checks':checks,'pilot_bytes':3104,'corpus_bytes':len(fixtures)+len(answers),'original_code_sha256':oracle.hashes,
  'scope':'Original prelaunch constructor, commandcallbacks, real designation helpers, flightfactory andactivation copy. Full allocator-filled images compared with pointer identities canonicalized. Half the fixtures supply explicit post-constructor mode/enable state for command coverage; no seeker observation fixture is used.',
  'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),
  'sources':{str(p.relative_to(ROOT)):sha(p) for p in (src/'ir_manager_factory.h',src/'ir_manager_commands.h',src/'tools/ir_manager_factory_driver.cpp',src/'tools/ir_manager_factory_oracle.py',Path(__file__))},
  'status':'pass' if len(checks)==4 and all(v['code']==0 for v in checks.values()) else 'fail'}
 budget.json(out/(prefix+'-validation.json'),report);print(json.dumps({'status':report['status'],'cases':report['cases'],'checks':checks}));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
