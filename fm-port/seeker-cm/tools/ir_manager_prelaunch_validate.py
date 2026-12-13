"""Grouped end-batch complete prelaunch parent/state trace validation."""
import hashlib,json,os,random,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from ir_manager_prelaunch_oracle import IrPrelaunchOracle
from validate import wsl
def corpus():
 rng=random.Random(0x26106914402b450);modes=(0,0x10,0x20,0x21,0x30,0x31,0x40,0x50,0x60)
 for n in range(256):
  f=bytearray(2460);fp=lambda o,v:struct.pack_into('<f',f,o,v)
  for o,v in ((0x24,.5),(0x28,1.),(0x2c,3.),(0x40,2.),(0x44,10000.),(0x48,400.),(0x1f4,.1)):fp(o,v)
  f[0x30]=(n//2)%2;f[0x31]=(n//3)%2;struct.pack_into('<I',f,0x38,n%3);f[0x3c]=(n//5)%2;f[0x4d]=(n//7)%2;f[0x80]=1;f[0x81]=(n//11)%2;f[0x105]=n%3==0;f[0x13c]=(n//13)%2;f[0x1f8]=(n//17)%2
  for offset in (0x88,0x140):
   struct.pack_into('<I',f,offset,4);fp(offset+0x30,.99 if offset==0x88 else .9);f[offset+0x7c]=offset==0x88;struct.pack_into('<H',f,offset+0x7e,15);struct.pack_into('<H',f,offset+0x80,0x1234);fp(offset+0x8c,1.)
  # These fields overlap packet slots and therefore are applied in native
  # parent-layout order after constructing both optical packets.
  f[0x13c]=(n//13)%2;fp(0xbc,.14);fp(0xd8,0.)
  s=532;struct.pack_into('<I',f,s+0x58,modes[n%len(modes)]);fp(s+0x5c,(8.,9.5,10.)[(n//3)%3]);fp(s+0x60,9.);f[s+0x64]=(n//7)%2;f[s+0x65]=255;f[s+0x78]=1;f[s+0x110]=(n//3)%2
  struct.pack_into('<3f',f,s+0x84,1.,.1,.2);fp(s+0xa4,1.);fp(s+0xa8,5000.);f[s+0xac]=1;f[s+0xe0]=(n//5)%2;struct.pack_into('<3f',f,s+0xe4,5000.,2000.,0.)
  struct.pack_into('<I',f,812,(0x88,0x140)[n%2]);q=((0.,0.,0.,1.),(.1,.2,.3,.9))[(n//9)%2]
  old=[10.,2000.,30.,*q,500.,2.,1.,0.,0.,0.,10.];new=[20.,2000.,30.,*q,500.,2.,1.,0.,0.,0.,10.+1/48.]
  struct.pack_into('<28f',f,816,*old,*new);struct.pack_into('<f7I',f,928,.5,n%2,n%19!=0,n%23!=0,17,n%4,n%2,0)
  for j in range(4):
   o=956+j*80;struct.pack_into('<I',f,o,j);f[o+2]=j%2;struct.pack_into('<3f',f,o+4,20.,2000.,30.);f[o+0x10]=(n+j)%3;struct.pack_into('<7f',f,o+0x14,10.,5000.,2100.,200.,1.,.1,.2);f[o+0x30]=(n+j)%2
   struct.pack_into('<3f',f,o+0x34,-20.,2.,3.);f[o+0x48]=j%2;f[o+0x49]=(n+j)%3;f[o+0x4a]=j;struct.pack_into('<I',f,o+0x4c,0xffffffff)
  struct.pack_into('<II2fI f',f,1276,n%5,1<<(n%4),.25,(.1,-1.,1.)[n%3],0x101,.5)
  for j in range(5):
   at=1300+j*232;f[at:at+104]=f[s+0x70:s+0xd8];struct.pack_into('<3f',f,at+20,1.,.01*j,.02*j);fp(at+52,1.+j);fp(at+56,5000.+j);f[at+60]=1
   struct.pack_into('<5fI7fII',f,at+104,.1,.2,.01,.02,.03,(n+j)%3==0,1.,0.,0.,float((n+j)%5),.25*j,.5*j,.75*j,j%2,0);struct.pack_into('<i',f,at+228,-1)
  yield bytes(f)
def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);out=ROOT/'outputs/seeker-cm';src=ROOT/'fm-port/seeker-cm';tool=ref.parent/'tools';_,Budget=references(ref)
 plan=json.loads((out/'connected-mechanisms-plan.json').read_text());ledger=json.loads((out/'.benchmark-output.json').read_text())
 if ledger['total_limit']!=plan['ceiling_bytes']:raise ValueError('Wait for root to restore retained ceiling')
 budget=Budget(out,'ir-manager-prelaunch-validation',limits={'summary':plan['summary_per_run'],'diagnostic':plan['diagnostic_per_run'],'total':plan['ceiling_bytes']},reason=plan['purpose'])
 oracle=IrPrelaunchOracle(ref,binary);fixtures=bytearray();answers=bytearray()
 for fixture in corpus():
  result=oracle.evaluate_prelaunch(fixture);fixtures.extend(fixture);answers.extend(result)
  if len(fixtures)+len(answers)>1000000:raise ValueError('Prelaunch corpus ceiling')
 for name,data in [('ir-manager-prelaunch-fixtures.bin',fixtures),('ir-manager-prelaunch-expected.bin',answers)]:
  if not budget.write(out/name,lambda f,d=data:f.write(d),kind='diagnostic'):raise ValueError('Prelaunch evidence missing')
 checks={};flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno']
 def run(label,args,env=None):
  p=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':p.returncode,'stdout':p.stdout[-6000:],'stderr':p.stderr[-4000:]};return p.returncode==0
 if run('native_build',['wsl.exe','--exec','g++',*flags,wsl(src/'tools/ir_manager_prelaunch_driver.cpp'),'-o',wsl(out/'ir-manager-prelaunch-native')]):run('native',['wsl.exe','--exec',wsl(out/'ir-manager-prelaunch-native'),wsl(out/'ir-manager-prelaunch-fixtures.bin'),wsl(out/'ir-manager-prelaunch-expected.bin')])
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/ir_manager_prelaunch_driver.cpp'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/'ir-manager-prelaunch.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),'ir-manager-prelaunch','2460','296',str(tool/'live-browser/node_modules/playwright')],env)
 report={'cases':len(fixtures)//2460,'checks':checks,'pilot_bytes':2756,'corpus_bytes':len(fixtures)+len(answers),'original_code_sha256':oracle.hashes,
  'scope':'Full14402b450 with real143666d20/143666960/14550b1f0 helpers, supplied five-entry seeker response stream and provider readiness. Lock transitions, dual packet selection and predictive-body callback trace. Target IDs are absent; world eligibility is separately tested.',
  'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),
  'sources':{str(p.relative_to(ROOT)):sha(p) for p in (src/'ir_manager_prelaunch.h',src/'ir_world_designation.h',src/'tools/ir_manager_prelaunch_driver.cpp',src/'tools/ir_manager_prelaunch_oracle.py',Path(__file__))},
  'status':'pass' if len(checks)==4 and all(v['code']==0 for v in checks.values()) else 'fail'}
 budget.json(out/'ir-manager-prelaunch-validation.json',report);print(json.dumps({'status':report['status'],'cases':report['cases'],'checks':checks}));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
