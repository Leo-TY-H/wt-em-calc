"""Original classification slice versus C++ on native/Node/Chromium."""
import hashlib,json,os,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from classification_oracle import ClassificationOracle
from validate import wsl

def corpus(out):
 raw=(out/'cm-properties.bin').read_bytes();report=json.loads((out/'cm-properties.json').read_text())
 if report['status']!='complete' or hashlib.sha256(raw).hexdigest()!=report['packet_sha256']:raise ValueError('Incomplete CM properties')
 for offset in range(0,len(raw),844):yield raw[offset:offset+844]+bytes(8)
 # Every IR emission and radar multiplier separately; strict zero boundary,
 # negative values, signed zero, smallest positive/negative finite subnormal.
 for cloud in (0,1,2):
  for offset in [0x24+28*i for i in range(10)]+[0x13c+28*i for i in range(18)]:
   for bits in (0,0x80000000,1,0x80000001,0x3f800000,0xbf800000,0x7f7fffff):
    packet=bytearray(852);packet[0x33c]=cloud;struct.pack_into('<I',packet,offset,bits)
    struct.pack_into('<2i',packet,844,7,11);yield bytes(packet)
 for cloud in (0,1,2):
  for weights in ((0,0),(-1,-1),(2147483647,2147483647)):
   packet=bytearray(852);packet[0x33c]=cloud
   for offset in [0x24+28*i for i in range(10)]+[0x13c+28*i for i in range(18)]:struct.pack_into('<f',packet,offset,1.)
   struct.pack_into('<2i',packet,844,*weights);yield bytes(packet)

def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);tool=ref.parent/'tools';out=ROOT/'outputs/seeker-cm';src=ROOT/'fm-port/seeker-cm'
 _,Budget=references(ref);budget=Budget(out,'cm-classification-validation');oracle=ClassificationOracle(ref,binary)
 fixtures=bytearray();answers=bytearray();count=0
 for f in corpus(out):
  answers.extend(oracle.classify(f[:844],f[844:]));fixtures.extend(f);count+=1
  if len(fixtures)+len(answers)>1000000:raise ValueError('Classification finite corpus reserve')
 for name,data in [('classification-fixtures.bin',fixtures),('classification-expected.bin',answers)]:budget.write(out/name,lambda f,d=data:f.write(d),kind='diagnostic')
 flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno'];checks={}
 def run(label,args,env=None):
  r=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':r.returncode,'stdout':r.stdout[-4000:],'stderr':r.stderr[-4000:]};return r.returncode==0
 if run('native_build',['wsl.exe','--exec','g++',*flags,wsl(src/'tools/classification_driver.cpp'),'-o',wsl(out/'classification-native')]):run('native',['wsl.exe','--exec',wsl(out/'classification-native'),wsl(out/'classification-fixtures.bin'),wsl(out/'classification-expected.bin')])
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/classification_driver.cpp'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/'classification.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),'classification','852','8',str(tool/'live-browser/node_modules/playwright')],env)
 report={'cases':count,'checks':checks,'scope':'Finite loaded signatures; strict-positive IR emissions and cloud radar multipliers; exact wrapping mixture-weight increments. Not loadout selection or ammunition consumption.',
  'original_code_sha256':oracle.hashes,'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),
  'sources':{str(p.relative_to(ROOT)):sha(p) for p in (src/'countermeasure_classification.h',src/'countermeasure_inventory.h',src/'tools/classification_driver.cpp',src/'tools/classification_oracle.py',src/'tools/component_check.cjs',Path(__file__))},
  'status':'pass' if len(checks)==4 and all(c['code']==0 for c in checks.values()) else 'fail'}
 budget.json(out/'classification-validation.json',report);print(json.dumps(report));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
