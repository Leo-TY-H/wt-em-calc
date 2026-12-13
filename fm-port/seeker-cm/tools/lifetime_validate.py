"""Current Rocket frame lifetime gate; continuation is distinct from deletion."""
import hashlib,json,os,random,struct,subprocess,sys
from pathlib import Path
import unicorn as uc
from unicorn import x86_const as x
from common import ROOT,references,sha
from native_oracle import Oracle
from validate import wsl
START,END=0x141413cc2,0x141413d79
class LifetimeOracle(Oracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary);code=self.pe.read(START,END-START);self.map(START,code);self.hashes={hex(START):hashlib.sha256(code).hexdigest()}
  for end in (0x141413ce4,END):self.m.hook_add(uc.UC_HOOK_CODE,lambda m,a,s,u:m.emu_stop(),begin=end,end=end)
 def guard(self,m,a,size,_):
  if START<=a<=END:return
  return super().guard(m,a,size,_)
 def evaluate_gate(self,f):
  entity=self.base+0x1000;self.m.mem_write(entity,bytes(0x808));self.m.mem_write(entity+0x384,f[:4]);self.m.mem_write(entity+0x75c,f[4:8]);self.m.mem_write(entity+0x784,f[8:12]);self.m.mem_write(entity+0xec,f[12:24]);self.m.mem_write(entity+0x244,f[24:36]);self.m.mem_write(entity+0x758,f[40:41]);self.m.mem_write(self.sp+0x60,f[36:40])
  for reg,value in ((x.UC_X86_REG_RSI,entity),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(reg,value)
  self.m.emu_start(START,self.stop,count=100)
  at=self.m.reg_read(x.UC_X86_REG_RIP)
  if at not in (0x141413ce4,END):raise ValueError('Lifetime branch did not reach a documented boundary')
  return struct.pack('<2I',at==END,self.m.mem_read(entity+0x758,1)[0])
def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);out=ROOT/'outputs/seeker-cm';src=ROOT/'fm-port/seeker-cm';tool=ref.parent/'tools';_,Budget=references(ref);budget=Budget(out,'lifetime-validation');oracle=LifetimeOracle(ref,binary)
 fixtures=bytearray();answers=bytearray();rng=random.Random(0x261069141413cc2)
 def add(birth,life,limit,origin,position,now,flag):
  f=struct.pack('<10fB7x',birth,life,limit,*origin,*position,now,flag);fixtures.extend(f);answers.extend(oracle.evaluate_gate(f))
 for n in range(128):
  birth=rng.choice([0.,1.,100.]);life=rng.choice([0.,1.8,4.4,15.]);deadline=struct.unpack('<f',struct.pack('<f',birth+struct.unpack('<f',struct.pack('<f',life))[0]))[0]
  limit=rng.choice([-1.,-0.,0.,1.,10.,1000.]);position=[rng.uniform(-1000,1000) for _ in range(3)]
  if n%4==0:position=[limit,0.,0.]
  add(birth,life,limit,[0.,0.,0.],position,rng.choice([deadline-.001,deadline,deadline+.001]),n%3)
 for value in (float('nan'),float('inf'),-float('inf'),-0.,0.,1e20):
  for slot in range(4):
   row=[0.,1.,10.,.5];row[slot]=value;add(row[0],row[1],row[2],[0.,0.,0.],[10.,0.,0.],row[3],2)
 for name,data in [('lifetime-fixtures.bin',fixtures),('lifetime-expected.bin',answers)]:
  if not budget.write(out/name,lambda f,d=data:f.write(d),kind='diagnostic'):raise ValueError('Lifetime evidence missing')
 flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno'];checks={}
 def run(label,args,env=None):
  r=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':r.returncode,'stdout':r.stdout[-4000:],'stderr':r.stderr[-4000:]};return r.returncode==0
 if run('native_build',['wsl.exe','--exec','g++',*flags,wsl(src/'tools/lifetime_driver.cpp'),'-o',wsl(out/'lifetime-native')]):run('native',['wsl.exe','--exec',wsl(out/'lifetime-native'),wsl(out/'lifetime-fixtures.bin'),wsl(out/'lifetime-expected.bin')])
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/lifetime_driver.cpp'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/'lifetime.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),'lifetime','48','8',str(tool/'live-browser/node_modules/playwright')],env)
 report={'status':'pass' if len(checks)==4 and all(v['code']==0 for v in checks.values()) else 'fail','cases':len(fixtures)//48,'checks':checks,'pilot_bytes':56,'corpus_bytes':len(fixtures)+len(answers),'original_code_sha256':oracle.hashes,
  'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),'scope':'Only native time/range gate and sticky expiry flag. Complete frame callback, disposal and world enumeration remain separate; no removal on expiry is invented.',
  'sources':{str(p.relative_to(ROOT)):sha(p) for p in (src/'projectile_lifetime.h',src/'tools/lifetime_driver.cpp',Path(__file__))}}
 budget.json(out/'lifetime-validation.json',report);print(json.dumps({'status':report['status'],'cases':report['cases'],'checks':{k:{'code':v['code'],'stdout':v['stdout'],'stderr':v['stderr']} for k,v in checks.items()}}));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
