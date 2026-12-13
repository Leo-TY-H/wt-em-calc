"""Prepared grouped validation for current full CM attachment getter chain.

Run only in the root's coordinated validation batch. Source generation is
separate; this suite executes current original code and both scalar dispatches.
"""
import gzip,hashlib,json,os,random,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from cm_attachment_oracle import CmAttachmentOracle
from validate import wsl
def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);out=ROOT/'outputs/seeker-cm';src=ROOT/'fm-port/seeker-cm';tool=ref.parent/'tools';_,Budget=references(ref)
 plan=json.loads((out/'connected-mechanisms-plan.json').read_text());ceiling=plan['ceiling_bytes'];ledger=json.loads((out/'.benchmark-output.json').read_text())
 if ceiling!=150000000 or ledger['total_limit']!=ceiling:raise ValueError('Root connected-mechanisms budget must be active; do not validate during a temporary Ghidra import')
 budget=Budget(out,'cm-attachment-validation',limits={'summary':1000000,'diagnostic':25000000,'total':ceiling},reason=plan['purpose']);oracle=CmAttachmentOracle(ref,binary)
 fixtures=bytearray();answers=bytearray();rng=random.Random(0x26106914144a020);counts={'scalar_cosine':0,'synthetic':0,'current_emitter_inputs':0}
 identity=[1.,0.,0.,0.,1.,0.,0.,0.,1.,0.,0.,0.]
 def fixture(kind,n):
  f=bytearray(784);flags=[1,1|4|8,1|2,1|2|4|8,1|4|8|16|32|64,1|4|8|16,4|8|16|32|64][n%7]
  struct.pack_into('<IIfIiiiiii3dff',f,0,kind,n%2,rng.choice([0.,-0.,1e-9,1.1920928955078125e-7,.25,-.5,1.5707963705062866,3.1415927410125732,8.]),flags,(-1,0,1,2,3,4)[n%6],n%5,3,3,3,3,1.,2.,.5,3.,.5)
  f[72:77]=bytes([(n//2)%2,(n//4)%2,(n//8)%2,(n//3)%2,(n//5)%3]);struct.pack_into('<i',f,80,3)
  for offset,length in ((96,60),(336,12),(384,12),(432,12),(480,16),(544,48)):
   struct.pack_into('<'+'f'*length,f,offset,*[rng.uniform(-1.5,1.5) for _ in range(length)])
  f[736:784]=b'\xa5'*48;return f
 def add(f,kind):
  data=bytes(f);result=oracle.evaluate_attachment(data);fixtures.extend(data);answers.extend(result);counts[kind]+=1
 try:
  angles=[0.,-0.,1e-20,-1e-20,.0001220703125,-.0001220703125,.0078125,-.0078125,.7853981852531433,-.7853981852531433,1.5707963705062866,-1.5707963705062866,3.1415927410125732,-3.1415927410125732,4.71238899230957,-4.71238899230957,6.2831854820251465,-6.2831854820251465,8.,-8.]
  angles += [rng.uniform(-8.,8.) for _ in range(44)]
  for dispatch in (0,1):
   for value in angles:
    f=fixture(1,dispatch);struct.pack_into('<I',f,4,dispatch);struct.pack_into('<f',f,8,value);add(f,'scalar_cosine')
  for n in range(288):add(fixture((0,2,3)[n%3],n),'synthetic')
  frames=json.loads(gzip.decompress((out/'cm-loaded-emitter-frames.json.gz').read_bytes()))
  n=0
  for model in frames['models'].values():
   for row in model['emitters'].values():
    f=fixture((0,2,3)[n%3],n);struct.pack_into('<60f',f,96,*(identity*5));struct.pack_into('<12I',f,96,*row['frame_bits'])
    struct.pack_into('<12f',f,336,*identity);struct.pack_into('<12f',f,384,*identity);struct.pack_into('<12I',f,432,*row['frame_bits']);struct.pack_into('<I',f,20,4)
    for j in range(4):struct.pack_into('<12I',f,544+j*48,*row['frame_bits'])
    # The model frame is real input, but its placement among resolved gun
    # transforms remains a numerical fixture, not claimed live field binding.
    add(f,'current_emitter_inputs');n+=1
 finally:oracle.math.close()
 if len(fixtures)+len(answers)>1000000:raise ValueError('Attachment corpus exceeds predeclared compact ceiling')
 for name,data in [('cm-attachment-fixtures.bin',fixtures),('cm-attachment-expected.bin',answers)]:
  if not budget.write(out/name,lambda f,d=data:f.write(d),kind='diagnostic'):raise ValueError('Attachment evidence missing')
 checks={};flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno']
 def run(label,args,env=None):
  r=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':r.returncode,'stdout':r.stdout[-6000:],'stderr':r.stderr[-4000:]};return r.returncode==0
 if run('native_build',['wsl.exe','--exec','g++',*flags,wsl(src/'tools/cm_attachment_driver.cpp'),'-o',wsl(out/'cm-attachment-native')]):run('native',['wsl.exe','--exec',wsl(out/'cm-attachment-native'),wsl(out/'cm-attachment-fixtures.bin'),wsl(out/'cm-attachment-expected.bin')])
 lib=tool/'emsdk/upstream/emscripten/cache/sysroot/lib/wasm32-emscripten'
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/cm_attachment_driver.cpp'),str(lib/'libc.a'),str(lib/'libcompiler_rt.a'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/'cm-attachment.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),'cm-attachment','784','64',str(tool/'live-browser/node_modules/playwright')],env)
 names=['cm_attachment.h','cm_attachment_basis.h','cm_attachment_composition.h','cm_attachment_math.h','cm_attachment_getter.h','tools/cm_attachment_generate.py','tools/cm_attachment_generate_parts.py','tools/cm_attachment_driver.cpp','tools/cm_attachment_oracle.py','tools/cm_attachment_validate.py']
 report={'status':'pass' if len(checks)==4 and all(r['code']==0 for r in checks.values()) else 'fail','cases':len(fixtures)//784,'case_types':counts,'checks':checks,'corpus_bytes':len(fixtures)+len(answers),'pilot_bytes':848,'original_code_sha256':oracle.hashes,'scalar_code_sha256':oracle.math.scalar_hashes,
  'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),'sources':{str((src/name).relative_to(ROOT)):sha(src/name) for name in names},
  'scope':'Full numeric 14144a020, 141448ff0 and 141436160 with resolved gun/caller/slot/emitter data; actual scalar sine/cosine and original clock branches. Virtual getter results supplied and complete order recorded. Initial emitter inputs are current native outputs. Live field producers/group selection remain separate; cosine domain finite abs<=8.'}
 budget.json(out/'cm-attachment-validation.json',report);print(json.dumps({'status':report['status'],'cases':report['cases'],'checks':{k:{'code':v['code'],'stdout':v['stdout'],'stderr':v['stderr']} for k,v in checks.items()}}));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
