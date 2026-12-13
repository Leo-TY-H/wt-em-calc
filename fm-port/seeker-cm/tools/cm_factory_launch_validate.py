"""Prepared launch quaternion variation suite; root coordinated batch only."""
import hashlib,json,os,random,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from cm_factory_launch_oracle import CmFactoryLaunchOracle
from validate import wsl
def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);out=ROOT/'outputs/seeker-cm';src=ROOT/'fm-port/seeker-cm';tool=ref.parent/'tools';_,Budget=references(ref)
 plan=json.loads((out/'connected-mechanisms-plan.json').read_text());ceiling=plan['ceiling_bytes'];ledger=json.loads((out/'.benchmark-output.json').read_text())
 if ceiling!=150000000 or ledger['total_limit']!=ceiling:raise ValueError('Root connected-mechanisms budget must be active')
 budget=Budget(out,'cm-launch-variation-validation',limits={'summary':1000000,'diagnostic':25000000,'total':ceiling},reason=plan['purpose']);oracle=CmFactoryLaunchOracle(ref,binary);fixtures=bytearray();answers=bytearray();rng=random.Random(0x261069143c40890)
 motor_meta=json.loads((out/'cm-motors.json').read_text());motors=(out/'cm-motors.bin').read_bytes();deviations=[struct.unpack_from('<f',motors,p['offset']+0x1e4)[0] for p in motor_meta['profiles']]
 try:
  for n in range(384):
   f=bytearray(64);deviation=deviations[n%24] if n<192 else (-1.,0.,15.,25.,90.)[n%5];factor=(0.,.5,1.,2.)[(n//2)%4];source_seed=0 if n%7==0 else rng.getrandbits(32);q=[rng.uniform(-1,1) for _ in range(4)];norm=sum(v*v for v in q)**.5;q=[v/norm for v in q]
   struct.pack_into('<2f3I4f',f,0,deviation,factor,source_seed,rng.getrandbits(32),n%2,*q);result=oracle.evaluate(bytes(f));fixtures.extend(f);answers.extend(result)
   if n==0 and (len(f)+len(result))*768+10000>1000000:raise ValueError('Launch variation corpus exceeds compact ceiling')
  for n in range(384):
   f=bytearray(64);packet=motors[motor_meta['profiles'][n%24]['offset']:][:496];deviation=deviations[n%24] if n<192 else (-1.,0.,15.,25.,90.)[n%5];q=[rng.uniform(-1,1) for _ in range(4)];norm=sum(v*v for v in q)**.5;q=[v/norm for v in q]
   struct.pack_into('<2f3I4f3f',f,0,deviation,(0.,.5,1.,2.)[(n//2)%4],0 if n%7==0 else rng.getrandbits(32),rng.getrandbits(32),n%2,*q,*[rng.uniform(-1000,1000) for _ in range(3)])
   if n<192:
    f[48:52]=packet[8:12];f[52:56]=packet[0x1dc:0x1e0];flags=struct.unpack_from('<I',packet)[0]<<8|int(bool(packet[0x1d8]))
   else:struct.pack_into('<2f',f,48,(0.,1.)[n%2],(0.,20.,70.,200.)[n%4]);flags=((n%5)<<8)|(n%2)
   struct.pack_into('<If',f,56,0x80000000|flags,struct.unpack('<f',oracle.pe.read(0x147b27c00,4))[0]);result=oracle.evaluate(bytes(f));fixtures.extend(f);answers.extend(result)
 finally:oracle.math.close()
 header=('#pragma once\n// Current147b25000..147b25800; SHA256 '+hashlib.sha256(oracle.table).hexdigest()+'\nstatic constexpr unsigned cm_launch_table_bits[512]={'+','.join(hex(v)+'u' for v in struct.unpack('<512I',oracle.table))+'};\n').encode()
 for name,data in [('cm-launch-table.h',header),('cm-launch-table.bin',oracle.table),('cm-factory-launch-fixtures.bin',fixtures),('cm-factory-launch-expected.bin',answers)]:
  if not budget.write(out/name,lambda f,d=data:f.write(d),kind='diagnostic'):raise ValueError('Launch variation evidence incomplete')
 checks={};flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno']
 def run(label,args,env=None):
  r=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':r.returncode,'stdout':r.stdout[-6000:],'stderr':r.stderr[-4000:]};return r.returncode==0
 if run('native_build',['wsl.exe','--exec','g++',*flags,'-I'+wsl(out),wsl(src/'tools/cm_factory_launch_driver.cpp'),'-o',wsl(out/'cm-factory-launch-native')]):run('native',['wsl.exe','--exec',wsl(out/'cm-factory-launch-native'),wsl(out/'cm-factory-launch-fixtures.bin'),wsl(out/'cm-factory-launch-expected.bin')])
 lib=tool/'emsdk/upstream/emscripten/cache/sysroot/lib/wasm32-emscripten'
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,'-I'+str(out),str(src/'tools/cm_factory_launch_driver.cpp'),str(lib/'libc.a'),str(lib/'libcompiler_rt.a'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/'cm-factory-launch.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),'cm-factory-launch','64','32',str(tool/'live-browser/node_modules/playwright')],env)
 names=['cm_factory_launch.h','tools/cm_factory_launch_driver.cpp','tools/cm_factory_launch_oracle.py','tools/cm_factory_launch_validate.py']
 report={'status':'pass' if len(checks)==4 and all(r['code']==0 for r in checks.values()) else 'fail','cases':768,'case_types':{'current_motor_inputs_quaternion':192,'numeric_quaternion':192,'current_motor_inputs_velocity':192,'numeric_velocity':192},'pilot_bytes':96,'corpus_bytes':len(fixtures)+len(answers)+len(header)+len(oracle.table),'checks':checks,'original_code_sha256':oracle.hashes,'scalar_code_sha256':oracle.math.scalar_hashes,'table_sha256':hashlib.sha256(oracle.table).hexdigest(),'motor_packet_sha256':sha(out/'cm-motors.bin'),'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),'sources':{str((src/name).relative_to(ROOT)):sha(src/name) for name in names},'scope':'Full143c40890 quaternion and143c40380 velocity initialization with original fast phase arithmetic, scalar math and table. Current24 packet deviations/start-speed fields included. Caller scale/quaternion/velocity and runtime global147b27c00 are supplied numerical fixtures (the latter uses its binary initializer); this is not claimed complete integrated release state.'}
 budget.json(out/'cm-factory-launch-validation.json',report);print(json.dumps({'status':report['status'],'cases':768,'checks':checks}));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
