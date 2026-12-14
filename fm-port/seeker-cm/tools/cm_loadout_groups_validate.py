"""Prepared original grouping/modification precedence comparison; root batch."""
import hashlib,json,os,random,struct,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha
from cm_loadout_groups_oracle import CmLoadoutGroupsOracle
from validate import wsl
def decoded(f):
 word=lambda at:struct.unpack_from('<I',f,at)[0];integer=lambda at:struct.unpack_from('<i',f,at)[0];vehicle={'modifications':{}};global_mods={};weapons=[];definitions={}
 def effects(a,b):
  d={}
  for key,code in (('bulletMod',a),('additiveBulletMod',b)):
   if code>=0:d[key]='' if code==0 else f'ammo{(code-1)&3}'
  return d
 for j in range(word(0)):
  at=32+j*32;flags=word(at);vehicle['modifications'][f'mod{j}']={'effects':effects(integer(at+4),integer(at+8))} if flags&1 else {};global_mods[f'mod{j}']={'effects':effects(integer(at+12),integer(at+16))} if flags&2 else {}
 for j in range(word(4)):
  at=288+j*48;flags=word(at+4);kind=('Weapon','weapon','other')[word(at)%3];d={'dummy':bool(flags&1),'bulletSetAvailiable':integer(at+8),'blk':f'weapon{j}','bullets':integer(at+12)}
  if flags&8:d['bulletsCartridge']=integer(at+16)
  weapons.append((kind,d))
  if flags&2:
   definition={}
   if not flags&16:definition['isBulletBelt']=bool(flags&4)
   if not flags&32:definition['bulletsCartridge']=integer(at+20)
   for k in range(4):
    if word(at+24)&(1<<k):definition[f'ammo{k}']={}
   definitions[f'weapon{j}']=definition
 return vehicle,global_mods,weapons,definitions,word(8)
def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);out=ROOT/'outputs/seeker-cm';src=ROOT/'fm-port/seeker-cm';tool=ref.parent/'tools';_,Budget=references(ref)
 plan=json.loads((out/'connected-mechanisms-plan.json').read_text());ceiling=plan['ceiling_bytes'];ledger=json.loads((out/'.benchmark-output.json').read_text())
 if ceiling!=150000000 or ledger['total_limit']!=ceiling:raise ValueError('Root connected-mechanisms budget must be active')
 budget=Budget(out,'cm-grouping-validation',limits={'summary':1000000,'diagnostic':25000000,'total':ceiling},reason=plan['purpose']);oracle=CmLoadoutGroupsOracle(ref,binary);fixtures=bytearray();answers=bytearray();rng=random.Random(0x2610691414a9450);reads=set()
 for n in range(192):
  f=bytearray(768);struct.pack_into('<3I',f,0,n%9,(n//3)%9,n%8)
  for j in range(8):
   at=32+j*32;struct.pack_into('<I4i',f,at,(n+j)%4,*[rng.randrange(-1,5) for _ in range(4)])
  for j in range(8):
   at=288+j*48;flags=(2 if (j+n)%7 else 0)|(4 if (j+n)%9==0 else 0)|(8 if (j+n)%2 else 0)|(1 if (j+n)%11==0 else 0)|(16 if (j+n)%13==0 else 0)|(32 if (j+n)%5==0 else 0)
   struct.pack_into('<2I4iI',f,at,(j+n)%3,flags,(-1,-1,0,-1,-1,2)[(j+n//2)%6],(0,30,60,120,320)[(n+j)%5],(-1,1,2,3)[(n+j)%4],(1,2,4)[(n+j)%3],rng.randrange(16))
  rows=oracle.evaluate(*decoded(f));reads.update(oracle.reads);result=bytearray(160);struct.pack_into('<II',result,0,0,len(rows))
  for j,row in enumerate(rows):name=0 if not row['modification'] else int(row['modification'][-1])+1;struct.pack_into('<Iiii',result,16+j*16,name,row['cartridges'],row['common_divisor'],row['ratio'])
  fixtures.extend(f);answers.extend(result)
  if n==0 and (len(f)+len(result))*192>1000000:raise ValueError('Grouping corpus estimate exceeds compact ceiling')
 for name,data in [('cm-loadout-groups-fixtures.bin',fixtures),('cm-loadout-groups-expected.bin',answers)]:
  if not budget.write(out/name,lambda f,d=data:f.write(d),kind='diagnostic'):raise ValueError('Grouping evidence incomplete')
 checks={};flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno']
 def run(label,args,env=None):
  r=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180);checks[label]={'command':args,'code':r.returncode,'stdout':r.stdout[-6000:],'stderr':r.stderr[-4000:]};return r.returncode==0
 if run('native_build',['wsl.exe','--exec','g++',*flags,wsl(src/'tools/cm_loadout_groups_driver.cpp'),'-o',wsl(out/'cm-loadout-groups-native')]):run('native',['wsl.exe','--exec',wsl(out/'cm-loadout-groups-native'),wsl(out/'cm-loadout-groups-fixtures.bin'),wsl(out/'cm-loadout-groups-expected.bin')])
 lib=tool/'emsdk/upstream/emscripten/cache/sysroot/lib/wasm32-emscripten'
 if run('wasm_build',[str(tool/'emsdk/upstream/bin/clang++.exe'),'--target=wasm32','-mbulk-memory','-nostdlib','-ffreestanding',*flags,str(src/'tools/cm_loadout_groups_driver.cpp'),str(lib/'libc.a'),str(lib/'libcompiler_rt.a'),'-Wl,--no-entry','-Wl,--export=test_input','-Wl,--export=test_output','-Wl,--export=test_evaluate','-o',str(out/'cm-loadout-groups.wasm')]):
  env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(tool/'live-browser/browsers');run('wasm_node_browser',['node',str(src/'tools/component_check.cjs'),str(out),'cm-loadout-groups','768','160',str(tool/'live-browser/node_modules/playwright')],env)
 names=['cm_loadout_groups.h','tools/cm_loadout_groups_driver.cpp','tools/cm_loadout_groups_oracle.py','tools/cm_loadout_groups_validate.py'];report={'status':'pass' if len(checks)==4 and all(r['code']==0 for r in checks.values()) else 'fail','cases':192,'pilot_bytes':928,'corpus_bytes':len(fixtures)+len(answers),'checks':checks,'original_code_sha256':oracle.hashes,'keys':sorted(reads),'input_sha256':hashlib.sha256(fixtures).hexdigest(),'answer_sha256':hashlib.sha256(answers).hexdigest(),'sources':{str((src/name).relative_to(ROOT)):sha(src/name) for name in names},'scope':'Original complete1414a9450 and1410abe00 over supplied decoded DataBlock/getter/asset/string/allocator services. Tests whole-child effects precedence, absent/empty bulletMod, first-compatible modification, filtering, cartridge ceiling and GCD ratios. Rows are compared semantically; raw parser, allocator identities and actual selected live loadout are separate.'}
 budget.json(out/'cm-loadout-groups-validation.json',report);print(json.dumps({'status':report['status'],'cases':192,'checks':checks}));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
