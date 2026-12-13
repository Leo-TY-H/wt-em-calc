"""Current native node transforms and compact installed emitter ancestry."""
import base64,gzip,hashlib,json,os,random,struct,subprocess,sys
from pathlib import Path
import zstandard
from common import ROOT,references,sha
from geometry_oracle import GeometryOracle
from cm_skeletons import exact
from validate import wsl

def fixture(count,valid,generation,limit,local,world,parents):
 if count>32:raise ValueError('Fixture layout ceiling')
 f=bytearray(4176);struct.pack_into('<IiII',f,0,count,valid,generation,limit)
 f[16:16+len(local)]=local;f[2064:2064+len(world)]=world;f[4112:4112+len(parents)]=parents;return bytes(f)

def synthetic():
 rng=random.Random(0x26106934006e0)
 for n in range(96):
  count=n%9;local=bytearray();world=bytearray();parents=bytearray()
  for i in range(count):
   matrix=[rng.uniform(-1.5,1.5) for _ in range(16)]
   for j in (3,7,11):matrix[j]=0.
   matrix[15]=1.;local.extend(struct.pack('<16f',*matrix));world.extend(struct.pack('<16f',*[rng.uniform(-2,2) for _ in range(16)]))
   parent=0xffff if i==0 else (0,i-1,i//2)[n%3];parents.extend(struct.pack('<H',parent))
  valid=(-1,0,count//2,count-1)[(n//9)%4] if count else -1
  if valid>=count:valid=count-1
  yield fixture(count,valid,(0,1,0xfffffffe,0xffffffff)[(n//3)%4],(0,count,max(0,count-1),0xffff)[(n//2)%4],local,world,parents)

def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);game=Path(sys.argv[3]);out=ROOT/'outputs/seeker-cm';src=ROOT/'fm-port/seeker-cm';tool=ref.parent/'tools'
 _,Budget=references(ref);budget=Budget(out,'emitter-geometry-validation');oracle=GeometryOracle(ref,binary)
 inputs=json.loads(gzip.decompress((out/'cm-emitter-inputs.json.gz').read_bytes()));fixtures=bytearray();answers=bytearray();poses={};original_nodes=0
 for f in synthetic():fixtures.extend(f);answers.extend(oracle.evaluate_geometry(f))
 for model,row in sorted(inputs['models'].items()):
  provenance=row['provenance'];path=(game/provenance['grp_path']).resolve()
  if not path.is_relative_to(game.resolve()):raise ValueError('Geometry source escaped game')
  with path.open('rb') as f:raw=exact(f,provenance['offset'],provenance['bytes'],path.stat().st_size)
  if hashlib.sha256(raw).hexdigest()!=provenance['stream_sha256']:raise ValueError('Installed skeleton stream changed '+model)
  flags,count=struct.unpack_from('<II',raw);size=flags&0xfffff;compressed=bool(count&0x80000000);count&=0x7fffffff
  if count!=row['node_count']:raise ValueError('Skeleton count changed')
  if compressed:
   tag=struct.unpack_from('<I',raw,8)[0]
   if tag>>30!=1:raise ValueError('Compression kind')
   data=zstandard.ZstdDecompressor().decompress(raw[12:12+(tag&0x3fffffff)],max_output_size=size)
  else:data=raw[8:8+size]
  if len(data)!=size:raise ValueError('Decoded skeleton size')
  records=[data[i*160:(i+1)*160] for i in range(count)];local=b''.join(r[:64] for r in records);world=b''.join(r[64:128] for r in records);parents=bytearray()
  for i,r in enumerate(records):
   parent=struct.unpack_from('<i',r,144)[0];parent=0xffff if parent<0 or parent==i*160 else parent//160
   if i and not 0<=parent<i:raise ValueError('Native ordered hierarchy precondition '+model)
   parents.extend(struct.pack('<H',parent))
  _,_,full=oracle.update(count,-1,2,count,local,world,parents);original_nodes+=count
  required=row['required_nodes'];mapping={r['index']:i for i,r in enumerate(required)};compact_local=bytearray();compact_world=bytearray();compact_parents=bytearray()
  for r in required:
   record=base64.b64decode(r['record_base64'])
   if record!=records[r['index']]:raise ValueError('Retained emitter record mismatch '+model)
   compact_local.extend(record[:64]);compact_world.extend(record[64:128]);compact_parents.extend(struct.pack('<H',0xffff if r['parent'] is None else mapping[r['parent']]))
  n=len(required);f=fixture(n,-1,2,n,compact_local,compact_world,compact_parents);result=oracle.evaluate_geometry(f)
  for r in required:
   actual=result[8+mapping[r['index']]*64:8+(mapping[r['index']]+1)*64]
   if actual!=full[r['index']*64:(r['index']+1)*64]:raise ValueError('Compacted ancestry altered native output '+model+'/'+r['name'])
  fixtures.extend(f);answers.extend(result)
  poses[model]={'source_stream_sha256':provenance['stream_sha256'],'emitter_world_matrix_bits':{name:list(struct.unpack_from('<16I',full,index*64)) for name,index in row['emitter_indices'].items()},'missing_emitters':row['missing_emitters']}
  if len(poses)%24==0:print(json.dumps({'model_trees_compared':len(poses)}),flush=True)
 if len(fixtures)+len(answers)>2000000:raise ValueError('Geometry corpus retention ceiling')
 for name,data in [('geometry-fixtures.bin',fixtures),('geometry-expected.bin',answers)]:
  if not budget.write(out/name,lambda f,d=data:f.write(d),kind='diagnostic'):raise ValueError('Geometry evidence missing')
 budget.json(out/'cm-emitter-poses.json.gz',{'status':'native_initial_tree_output','models':poses,'scope':'Initial native skeleton world matrices; body-relative emitter binding, missing-node behavior and any runtime animation still require their consumers.'},kind='diagnostic')
 flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno'];checks={}
 def run(label,args,env=None):
  r=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':r.returncode,'stdout':r.stdout[-4000:],'stderr':r.stderr[-4000:]};return r.returncode==0
 if run('native_build',['wsl.exe','--exec','g++',*flags,wsl(src/'tools/geometry_driver.cpp'),'-o',wsl(out/'geometry-native')]):run('native',['wsl.exe','--exec',wsl(out/'geometry-native'),wsl(out/'geometry-fixtures.bin'),wsl(out/'geometry-expected.bin')])
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/geometry_driver.cpp'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/'geometry.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),'geometry','4176','2056',str(tool/'live-browser/node_modules/playwright')],env)
 report={'cases':len(fixtures)//4176,'synthetic_cases':96,'installed_model_cases':len(poses),'original_full_tree_nodes':original_nodes,'checks':checks,
  'scope':'Complete current GeomNodeTree numeric world update: root, partial validity, generation wrap, requested index, ordered parent composition. Every retained emitter ancestry is compared with the full installed native tree before compact replay. No native missing-node fallback or weapon-body binding claim.',
  'original_code_sha256':oracle.hashes,'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),'emitter_inputs_sha256':sha(out/'cm-emitter-inputs.json.gz'),'poses_sha256':sha(out/'cm-emitter-poses.json.gz'),
  'sources':{str(p.relative_to(ROOT)):sha(p) for p in (src/'emitter_geometry.h',src/'tools/geometry_driver.cpp',src/'tools/geometry_oracle.py',src/'tools/cm_skeletons.py',Path(__file__))},
  'status':'pass' if len(checks)==4 and all(v['code']==0 for v in checks.values()) else 'fail'}
 budget.json(out/'geometry-validation.json',report);print(json.dumps({'status':report['status'],'cases':report['cases'],'models':len(poses),'full_tree_nodes':original_nodes,'checks':{k:{'code':v['code'],'stdout':v['stdout'],'stderr':v['stderr']} for k,v in checks.items()}}));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
