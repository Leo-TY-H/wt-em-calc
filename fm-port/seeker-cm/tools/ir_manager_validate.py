"""End-batch parent call choreography against original current instructions."""
import hashlib,json,os,random,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from ir_manager_oracle import IrManagerOracle
from validate import wsl
def corpus():
 rng=random.Random(0x26106914402dc30)
 for n in range(384):
  f=bytearray(1864);fp=lambda o,v:struct.pack_into('<f',f,o,v)
  for o,v in ((0x20,(0.,.5,1.)[n%3]),(0x40,(0.,1.,3.)[n%3]),(0x44,10000.),(0x110,.5),(0x20c,1.),(0x210,2.)):fp(o,v)
  f[0x30]=(n//2)%2;f[0x4c]=(n//4)%2;f[0x1f9]=(n//3)%2;f[0x1fc]=(n//7)%2;f[0x204]=(n//5)%2
  struct.pack_into('<H',f,0x106,0xff);struct.pack_into('<I',f,0x200,2)
  for o,v in ((0x38,.1),(0x74,(.05,.2)[n%2]),(0x98,10.)):fp(532+o,v)
  f[532+0x7c]=n%2;s=716
  for i in range(384):f[s+i]=(i*17+n*3)&255
  for o in (0,0xc8,0xe0,0x148):f[s+o:s+o+8]=bytes(8)
  f[s+8]=n%5!=0;f[s+0x4d]=(n//3)%2;f[s+0x150]=(n//7)%3;f[s+0x178]=n%4
  struct.pack_into('<I',f,s+0xd0,n%8);fp(s+0xd4,8.);f[s+0xd8]=255
  for o in range(0x154,0x178,4):fp(s+o,0.)
  fp(s+0x154,5000.);fp(s+0xf4,1.);fp(s+0xf8,0.);fp(s+0xfc,0.);fp(s+0x118,2000.);f[s+0x11c]=1
  q=((0.,0.,0.,1.),(.1,.2,.3,.9))[(n//11)%2];old_time=(9.99,10.01,-.01)[(n//9)%3];dt=(1/48.,0.,-.01)[(n//13)%3]
  old=[10.,2000.,30.,*q,500.,0.,1.,.1,.2,.3,old_time];new=[11.,2000.,30.,*q,500.+n*.01,1.,2.,.2,.1,.3,old_time+dt]
  struct.pack_into('<28f',f,1100,*old,*new);struct.pack_into('<fIf2iI',f,1212,.25,n%2,(0.,2.,5.)[n%3],n%4,(n+1)%4,4)
  for j in range(4):
   o=1236+j*80;struct.pack_into('<I',f,o,j);f[o+0x10]=(j+n)%3;f[o+0x48]=(j+n)%2;f[o+0x4a]=(j+n)%4
  f[1556:1660]=f[s+0xe0:s+0x148]
  struct.pack_into('<3f',f,1556+20,1.,n*.001,-n*.0005)
  struct.pack_into('<5f',f,1660,rng.uniform(-.2,.2),rng.uniform(-.2,.2),.1,.2,.3)
  struct.pack_into('<7fII',f,1680,1.,0.,0.,10.,.25,.5,.75,1,2)
  struct.pack_into('<ifif',f,1716,100,.7,101,.3)
  struct.pack_into('<Ii4fI2f4f8f',f,1780,(n//2)%2,-1,.1,.2,.3,.4,(n//3)%2,.5,.6,.7,.8,.9,1.,*range(8))
  yield bytes(f)
def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);out=ROOT/'outputs/seeker-cm';src=ROOT/'fm-port/seeker-cm';tool=ref.parent/'tools';_,Budget=references(ref)
 plan=json.loads((out/'connected-mechanisms-plan.json').read_text());ledger=json.loads((out/'.benchmark-output.json').read_text())
 if ledger['total_limit']!=plan['ceiling_bytes']:raise ValueError('Wait for root to restore retained ceiling')
 budget=Budget(out,'ir-manager-validation',limits={'summary':plan['summary_per_run'],'diagnostic':plan['diagnostic_per_run'],'total':plan['ceiling_bytes']},reason=plan['purpose'])
 oracle=IrManagerOracle(ref,binary);fixtures=bytearray();answers=bytearray()
 for fixture in corpus():
  result=oracle.evaluate_manager(fixture);fixtures.extend(fixture);answers.extend(result)
  if len(fixtures)+len(answers)>1000000:raise ValueError('Manager corpus ceiling')
 for name,data in [('ir-manager-fixtures.bin',fixtures),('ir-manager-expected.bin',answers)]:
  if not budget.write(out/name,lambda f,d=data:f.write(d),kind='diagnostic'):raise ValueError('Manager evidence missing')
 checks={};flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno']
 def run(label,args,env=None):
  p=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':p.returncode,'stdout':p.stdout[-6000:],'stderr':p.stderr[-4000:]};return p.returncode==0
 if run('native_build',['wsl.exe','--exec','g++',*flags,wsl(src/'tools/ir_manager_driver.cpp'),'-o',wsl(out/'ir-manager-native')]):run('native',['wsl.exe','--exec',wsl(out/'ir-manager-native'),wsl(out/'ir-manager-fixtures.bin'),wsl(out/'ir-manager-expected.bin')])
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/ir_manager_driver.cpp'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/'ir-manager.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),'ir-manager','1864','396',str(tool/'live-browser/node_modules/playwright')],env)
 report={'cases':len(fixtures)//1864,'checks':checks,'pilot_bytes':2260,'corpus_bytes':len(fixtures)+len(answers),'original_code_sha256':oracle.hashes,
  'scope':'Original primary parent14402dc30 with supplied seeker/controller results and no external provider. State bytes and numerical controller/seeker argument order are compared. INS numeric helper has a separate original-instruction suite; provider getter integration is not certified by this corpus.',
  'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),
  'sources':{str(p.relative_to(ROOT)):sha(p) for p in (src/'ir_manager.h',src/'tools/ir_manager_driver.cpp',src/'tools/ir_manager_oracle.py',Path(__file__))},
  'status':'pass' if len(checks)==4 and all(v['code']==0 for v in checks.values()) else 'fail'}
 budget.json(out/'ir-manager-validation.json',report);print(json.dumps({'status':report['status'],'cases':report['cases'],'checks':checks}));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
