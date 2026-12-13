"""Run only in the coordinated final batch; supplied return producer boundary."""
import hashlib,json,os,random,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from radar_observation_aggregate_oracle import RadarAggregateOracle
from validate import wsl
def corpus():
 rng=random.Random(0x261069144145740)
 for n in range(288):
  f=bytearray(2304);struct.pack_into('<4f',f,0,(.5,1.,2.)[n%3],(.1,1.,5.)[(n//3)%3],.5,2.);f[16:19]=bytes([(n//9)%2,(n//18)%2,(n//36)%2])
  matrix=([1.,0.,0.,0.,1.,0.,0.,0.,1.,100.,200.,300.],[.8,.6,0.,-.6,.8,0.,0.,0.,1.,0.,0.,0.], [1.1,.1,.2,.2,.9,.1,.05,.2,1.2,1.,2.,3.])[n%3];struct.pack_into('<12f',f,20,*matrix)
  f[68:72]=bytes([(n//3)%2,(n//6)%2,0x69,0x69]);struct.pack_into('<f',f,72,.75);f[76:404]=b'\x69'*328;struct.pack_into('<I',f,84,0)
  count=(0,1,2,3,4,5,15,16,17,24)[n%10];struct.pack_into('<2I',f,404,count,n//144);f[412]=n%2;struct.pack_into('<7f',f,416,2.,.1,.98,-.02,.03,4000.,-100.)
  for j in range(count):
   at=448+76*j;struct.pack_into('<IIQ',f,at,1 if (n+j)%5==0 else 0,(j%4)+1,1000+j);f[at+16:at+20]=bytes([(n+j)%2,(n+j//2)%2,0x69,0x69]);struct.pack_into('<f',f,at+20,.25*(1+j%4))
   strength=rng.choice([.5,1.,2.,10.]);vals=[strength,rng.choice([0.,.1,3.]),strength*.4,strength*rng.uniform(.8,1.),strength*rng.uniform(-.1,.1),strength*rng.uniform(-.1,.1),strength*.02,strength*.03,strength*rng.uniform(4000.,5000.),strength*20.,strength*rng.uniform(-200.,-100.),strength*5.]
   struct.pack_into('<12fi',f,at+24,*vals,123+j)
  yield bytes(f)
def main():
 ref,binary=map(Path,sys.argv[1:3]);out=ROOT/'outputs/seeker-cm';src=ROOT/'fm-port/seeker-cm';tool=ref.parent/'tools';_,Budget=references(ref)
 plan=json.loads((out/'connected-mechanisms-plan.json').read_text());ledger=json.loads((out/'.benchmark-output.json').read_text())
 if ledger['total_limit']!=plan['ceiling_bytes']:raise ValueError('Wait for retained workstream ceiling')
 budget=Budget(out,'radar-aggregate-validation',limits={'summary':1000000,'diagnostic':25000000,'total':plan['ceiling_bytes']},reason=plan['purpose']);oracle=RadarAggregateOracle(ref,binary);fixtures=bytearray();answers=bytearray()
 for f in corpus():
  result=oracle.evaluate_aggregate(f);fixtures.extend(f);answers.extend(result)
  if len(fixtures)+len(answers)>800000:raise ValueError('Aggregate corpus ceiling')
 for name,data in [('radar-aggregate-fixtures.bin',fixtures),('radar-aggregate-expected.bin',answers)]:
  if not budget.write(out/name,lambda stream,d=data:stream.write(d),kind='diagnostic'):raise ValueError('Aggregate evidence not retained')
 flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno'];checks={};driver=src/'tools/radar_observation_aggregate_driver.cpp'
 def run(label,args,env=None):
  r=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':r.returncode,'stdout':r.stdout[-6000:],'stderr':r.stderr[-4000:]};return r.returncode==0
 if run('native_build',['wsl.exe','--exec','g++',*flags,wsl(driver),'-o',wsl(out/'radar-aggregate-native')]):run('native',['wsl.exe','--exec',wsl(out/'radar-aggregate-native'),wsl(out/'radar-aggregate-fixtures.bin'),wsl(out/'radar-aggregate-expected.bin')])
 lib=tool/'emsdk/upstream/emscripten/cache/sysroot/lib/wasm32-emscripten'
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(driver),str(lib/'libc.a'),str(lib/'libcompiler_rt.a'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/'radar-aggregate.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),'radar-aggregate','2304','340',str(tool/'live-browser/node_modules/playwright')],env)
 report={'status':'pass' if len(checks)==4 and all(v['code']==0 for v in checks.values()) else 'fail','cases':len(fixtures)//2304,'checks':checks,'pilot_bytes':2644,'corpus_bytes':len(fixtures)+len(answers),'original_code_sha256':oracle.hashes,'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),'scope':'Current ordinary/strongest aggregation with supplied per-target returns and clutter. Includes 0..24 sources, native 16-source report cap, SIMD-width reductions, rejection output and visibility merge. Producer functions are not certified by this test.','sources':{str(p.relative_to(ROOT)):sha(p) for p in (src/'radar_observation_aggregate.h',driver,src/'tools/radar_observation_aggregate_oracle.py',Path(__file__))}}
 budget.json(out/'radar-aggregate-validation.json',report);print(json.dumps({'status':report['status'],'cases':report['cases'],'checks':checks}));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
