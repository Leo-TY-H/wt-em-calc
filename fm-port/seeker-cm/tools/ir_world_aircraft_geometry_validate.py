"""End-batch current-fleet aim geometry plus edge-domain comparison."""
import base64,gzip,hashlib,json,os,random,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from ir_world_aircraft_geometry_oracle import IrAircraftGeometryOracle
from validate import wsl
def corpus():
 rng=random.Random(0x261069143634dc0);catalogue=json.loads(gzip.decompress((ROOT/'outputs/seeker-cm/ir-world-aircraft-inputs.json.gz').read_bytes()));n=0
 for model,data in sorted(catalogue['models'].items()):
  rows={r['index']:r for r in data['required_nodes']}
  for index in data['aim_indices']:
   row=rows[index];raw=base64.b64decode(row['node48_base64']);state=base64.b64decode(row['state8_base64']);f=bytearray(144)
   struct.pack_into('<13f',f,0,0.,0.,0.,1000.+n,2000.,-30.,0.,0.,0.,0.,0.,0.,1.);f[52:80]=raw[20:48];f[80:128]=base64.b64decode(row['matrix1_base64']);struct.pack_into('<4I',f,128,raw[19],state[5],struct.unpack_from('<I',raw,4)[0],7);n+=1;yield bytes(f)
 for n in range(256):
  f=bytearray(144);q=((0.,0.,0.,1.),(.1,.2,.3,.9),(0.,.6,0.,.8))[n%3]
  struct.pack_into('<13f',f,0,10.,2000.,30.,1000.,2010.,-30.,0.,0.,0.,*q)
  low=[rng.uniform(-10,10) for _ in range(3)];width=(0.,1e-5,1e-4,.1,10.)[(n//3)%5]
  struct.pack_into('<7f',f,52,*low,*[v+width for v in low],(-1.,0.,1.)[(n//5)%3])
  matrix=[1.,0.,0.,0.,1.,0.,0.,0.,1.,10.,-5.,20.]
  if n%2:matrix=[rng.uniform(-2,2) for _ in range(12)]
  struct.pack_into('<12f4I',f,80,*matrix,(0,5)[n%2],(0,1,3,17)[(n//7)%4],0 if n%11==0 else 3,n%8);yield bytes(f)
def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);out=ROOT/'outputs/seeker-cm';src=ROOT/'fm-port/seeker-cm';tool=ref.parent/'tools';_,Budget=references(ref)
 plan=json.loads((out/'connected-mechanisms-plan.json').read_text());ledger=json.loads((out/'.benchmark-output.json').read_text())
 if ledger['total_limit']!=plan['ceiling_bytes']:raise ValueError('Wait for root to restore retained ceiling')
 budget=Budget(out,'ir-world-aircraft-geometry-validation',limits={'summary':plan['summary_per_run'],'diagnostic':plan['diagnostic_per_run'],'total':plan['ceiling_bytes']},reason=plan['purpose'])
 oracle=IrAircraftGeometryOracle(ref,binary);fixtures=bytearray();answers=bytearray()
 for fixture in corpus():
  result=oracle.evaluate_geometry(fixture);fixtures.extend(fixture);answers.extend(result)
  if len(fixtures)+len(answers)>500000:raise ValueError('Aircraft geometry corpus ceiling')
 prefix='ir-world-aircraft-geometry'
 for suffix,data in [('fixtures.bin',fixtures),('expected.bin',answers)]:
  if not budget.write(out/(prefix+'-'+suffix),lambda f,d=data:f.write(d),kind='diagnostic'):raise ValueError('Aircraft geometry evidence missing')
 checks={};flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno']
 def run(label,args,env=None):
  p=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':p.returncode,'stdout':p.stdout[-6000:],'stderr':p.stderr[-4000:]};return p.returncode==0
 if run('native_build',['wsl.exe','--exec','g++',*flags,wsl(src/'tools/ir_world_aircraft_geometry_driver.cpp'),'-o',wsl(out/(prefix+'-native'))]):run('native',['wsl.exe','--exec',wsl(out/(prefix+'-native')),wsl(out/(prefix+'-fixtures.bin')),wsl(out/(prefix+'-expected.bin'))])
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/ir_world_aircraft_geometry_driver.cpp'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/(prefix+'.wasm'))]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),prefix,'144','44',str(tool/'live-browser/node_modules/playwright')],env)
 report={'cases':len(fixtures)//144,'current_asset_entries':141,'checks':checks,'pilot_bytes':188,'corpus_bytes':len(fixtures)+len(answers),'original_code_sha256':oracle.hashes,
  'scope':'Full mesh-node bbox143634dc0 with actual inflation/transform helpers and original part direction144153f10; current141 selected aim entries plus256 edge cases. Supplied current collision-instance matrices, not a claim that rest transforms are immutable.',
  'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),'asset_evidence_sha256':sha(out/'ir-world-aircraft-inputs.json.gz'),
  'sources':{str(p.relative_to(ROOT)):sha(p) for p in (src/'ir_world_aircraft_geometry.h',src/'tools/ir_world_aircraft_geometry_driver.cpp',src/'tools/ir_world_aircraft_geometry_oracle.py',Path(__file__))},
  'status':'pass' if len(checks)==4 and all(v['code']==0 for v in checks.values()) else 'fail'}
 budget.json(out/(prefix+'-validation.json'),report);print(json.dumps({'status':report['status'],'cases':report['cases'],'checks':checks}));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
