import gzip,hashlib,json,os,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from sun_oracle import SunOracle
from observation_validate import corpus as ordinary_corpus
from validate import wsl

def corpus():
 for original in ordinary_corpus():yield original+bytes(64)
 for n,original in enumerate(ordinary_corpus()):
  f=bytearray(original+bytes(64))
  for i in range(10):struct.pack_into('<f',f,4+4*i,(0.,1.,1000.,5034.)[(n+i)%4])
  struct.pack_into('<f',f,0x44,(0.,1.,10.,1000.)[(n//4)%4])
  direction=((1.,.0005,0.),(.99,.1,.03),(-1.,.1,0.),(0.,1.,0.),(1.,0.,0.),(1.,-.1,0.))[(n//16)%6]
  struct.pack_into('<2I3fI2f2I3ffIf',f,1116,(n//96)%2,(n//192)%2,*direction,(0,1,4,512,1023)[(n//384)%5],(.0001,.1,1.)[(n//8)%3],(0.,.01,.1,24034.501953125)[(n//24)%4],(n//48)%2,(n//3)%2,.99,.05,-.03,(0.,.1,1.)[(n//12)%3],(n//6)%2,100.)
  yield bytes(f)

def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);tool=ref.parent/'tools';out=ROOT/'outputs/seeker-cm';_,Budget=references(ref);budget=Budget(out,'optical-sun-validation');oracle=SunOracle(ref,binary)
 fixtures=bytearray();answers=bytearray();n=0;accepted=0;rays=0;baseline=(out/'observation-expected.bin').read_bytes()
 for f in corpus():
  result=oracle.evaluate_sun(f)
  if n<4096 and result[:212]!=baseline[n*212:(n+1)*212]:raise ValueError('Original ordinary-regression reference changed')
  answers.extend(result);fixtures.extend(f);accepted+=struct.unpack_from('<I',result,108)[0];rays+=oracle.rays;n+=1
  if n==64:
   projected=(len(fixtures)+len(answers))*128
   if projected>25000000 or budget.usage()+projected+1000000>98000000:raise ValueError('Pilot exceeds storage reserve')
  if n%1024==0:print(json.dumps({'original_cases':n}),flush=True)
 retained=[]
 for name,data in [('sun-fixtures.bin',fixtures),('sun-expected.bin',answers)]:budget.write(out/name,lambda f,d=data:f.write(d),kind='diagnostic')
 avx_calls=oracle.native_math.exp_calls if oracle.native_math else 0
 if oracle.native_math:oracle.native_math.close()
 src=ROOT/'fm-port/seeker-cm';flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno'];checks={}
 def run(label,args,env=None):
  r=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':r.returncode,'stdout':r.stdout[-4000:],'stderr':r.stderr[-4000:]};return r.returncode==0
 if run('native_build',['wsl.exe','--exec','g++',*flags,wsl(src/'tools/sun_driver.cpp'),'-o',wsl(out/'sun-native')]):run('native',['wsl.exe','--exec',wsl(out/'sun-native'),wsl(out/'sun-fixtures.bin'),wsl(out/'sun-expected.bin')])
 lib=tool/'emsdk/upstream/emscripten/cache/sysroot/lib/wasm32-emscripten'
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/sun_driver.cpp'),str(lib/'libc.a'),str(lib/'libcompiler_rt.a'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/'sun.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),'sun','1180','280',str(tool/'live-browser/node_modules/playwright')],env)
 report={'cases':n,'ordinary_regression_cases':4096,'accepted':accepted,'rejected':n-accepted,'sun_ray_calls':rays,'checks':checks,'native_avx_exp_calls':avx_calls,'diagnostic_services':oracle.exp_reports,
  'scope':'Complete current unclustered IR observer including Sun prefix and aggregation; weather/ray/ordered candidate services supplied. Includes every original ordinary-observer fixture and compares original reference prefix bytes unchanged.',
  'original_code_sha256':oracle.hashes,'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),
  'sources':{str(p.relative_to(ROOT)):sha(p) for p in (src/'optical_sun.h',src/'optical_observation.h',src/'response_math.h',src/'tools/sun_driver.cpp',src/'tools/sun_oracle.py',src/'tools/component_check.cjs',src/'tools/native_power_windows.py',Path(__file__))},
  'status':'pass' if len(checks)==4 and all(c['code']==0 for c in checks.values()) else 'fail'}
 # Raw files are bounded temporary replay inputs. Retain one gzip copy each;
 # archive integrity is verified before removing only these owned raw files.
 for name,data in [('sun-fixtures.bin',fixtures),('sun-expected.bin',answers)]:
  p=out/(name+'.gz')
  def compress(f,d=data):
   with gzip.GzipFile(fileobj=f,mode='wb',mtime=0) as z:z.write(d)
  if budget.write(p,compress,kind='diagnostic'):
   with gzip.open(p,'rb') as stream:restored=stream.read(len(data)+1)
   if restored!=data:raise ValueError('Compressed replay integrity')
   raw=out/name
   if raw.read_bytes()!=data:raise ValueError('Owned raw replay input changed')
   raw.unlink();retained.append({'path':p.name,'gzip_bytes':p.stat().st_size,'raw_bytes':len(data),'raw_sha256':hashlib.sha256(data).hexdigest()})
 report['retained']=retained;report['replay_note']='component_check.cjs reads gzip directly; native driver accepts these same bytes decompressed to an owned temporary file.'
 budget.json(out/'sun-validation.json',report);print(json.dumps(report));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
