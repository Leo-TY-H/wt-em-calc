"""Build the provided FM source plus the proposed read-only export, in isolation.

Never patches/copies the runtime or page source. A forced include is equivalent
to the reviewable adapter include patch. Compiler products have finite limits;
all logs/summaries use the shared output budget. One compiler runs at a time.
"""
import argparse,json,os,re,subprocess,time
from pathlib import Path
from common import ROOT,references,sha
from validate import wsl

def main():
 ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--source',type=Path,required=True);ap.add_argument('--references',type=Path,required=True);ap.add_argument('--label',default='');ap.add_argument('--workstream-ceiling',type=int,default=100000000);ap.add_argument('--budget-reason');a=ap.parse_args()
 if a.label and not re.fullmatch('[0-9a-f]{8}',a.label):raise ValueError('Label must identify an eight-digit module hash')
 suffix='-'+a.label if a.label else ''
 _,Budget=references(a.references);out=ROOT/'outputs/seeker-cm';budget=Budget(out,'fm-export-build'+suffix,limits={'summary':1000000,'diagnostic':25000000,'total':a.workstream_ceiling},reason=a.budget_reason);build=out/('fm-build'+suffix);manifest=out/('fm-export-build'+suffix+'.json');source=a.source.resolve();src=source/'port/src';runtime=src/'runtime';gen=src/'gen';hand=src/'hand';adapter=source/'page/scripts/fm_live/fm_page.cpp';extra=ROOT/'fm-port/seeker-cm/fm_sensor_export.h';compiler=out/'tools/clang-18'
 if build.exists() and any(build.iterdir()):raise ValueError('Build directory already contains outputs; preserve and resume from its recorded ownership explicitly')
 build.mkdir(exist_ok=True)
 files=list(sorted(gen.glob('*.cpp')))+list(sorted((hand/'src').glob('*.cpp')))+list(sorted((hand/'stage3').glob('*.cpp')))+list(sorted((hand/'stage3/rt').glob('*.cpp')))
 files += [runtime/'src'/f'{name}.cpp' for name in 'rt_core rt_mem rt_kernel rt_int rt_float rt_p2 rt_snapshot rt_dispatch fm_api'.split()]+[adapter]
 for p in files:
  if not p.is_file() or not p.resolve().is_relative_to(source):raise ValueError('Source allowlist escaped reference tree')
 source_hashes={str(p):sha(p) for p in files+[extra,source/'port/src.sha256',runtime/'tools/wasm_features.py']}
 report={'owner':'seeker-cm workstream','status':'active','source':str(source),'source_sha256':source_hashes,'source_mutations':0,'files':len(files),'objects':[],
  'external_writer_exception':{'purpose':'Compile supplied read-only FM source with reviewed read-only adapter exports','owner':'seeker-cm workstream','compiler_file_ceiling_bytes':8000000,'compiler_products_ceiling_bytes':32000000,'workstream_ceiling_bytes':a.workstream_ceiling,'reason':a.budget_reason,'logs':'OutputBudget.drain','cleanup':'Retain final module and acceptance record; remove only listed objects after FM parity/read-only smoke checks pass'},'checks':{}}
 budget.json(manifest,report)
 flags=['--target=wasm32','-mcpu=mvp','-mmutable-globals','-msign-ext','-mbulk-memory','-nostdlib','-ffreestanding','-fno-exceptions','-fno-rtti','-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno','-DRT_CHECK=0','-DRT_LOG=0','-resource-dir','/usr/lib/llvm-18/lib/clang/18']
 includes=['-I'+wsl(p) for p in (runtime,runtime/'src',gen,hand,hand/'stage3')]
 wrapper="import os,resource,sys\ntry:os.setsid()\nexcept PermissionError:\n if os.getpgrp()!=os.getpid():raise\nprint('WT_FM_GROUP '+str(os.getpgrp()),flush=True)\nresource.setrlimit(resource.RLIMIT_FSIZE,(8000000,8000000))\nos.execv(sys.argv[1],sys.argv[1:])"
 def run(name,command):
  process=subprocess.Popen(command,stdout=subprocess.PIPE,stderr=subprocess.STDOUT);line=process.stdout.readline(128)
  if not line.startswith(b'WT_FM_GROUP '):raise ValueError('Owned build child did not establish its process group: '+line.decode(errors='replace'))
  group=int(line.split()[1])
  if group<=1:raise ValueError('Invalid owned process group')
  thread,stats=budget.drain(process.stdout,build/(name+'.log'));deadline=time.monotonic()+240
  while process.poll() is None:
   size=sum(p.stat().st_size for p in build.iterdir() if p.is_file())
   if size>32000000 or budget.usage()>a.workstream_ceiling-2000000 or time.monotonic()>deadline:
    # The child also has a kernel per-file limit; kill only this owned job.
    subprocess.run(['wsl.exe','--exec','/bin/kill','-KILL','--','-'+str(group)],capture_output=True,timeout=15);process.wait(timeout=30);thread.join(timeout=5);raise ValueError('Owned compiler product/time ceiling exceeded')
   time.sleep(.1)
  thread.join();report['checks'][name]={'command':command,'code':process.returncode,'log':stats};budget.json(manifest,report)
  if process.returncode:raise ValueError('Failed build step '+name)
 def compile_one(p):
  index=files.index(p);target=build/f'{index:02d}_{p.stem}.o';command=['wsl.exe','--exec','python3','-c',wrapper,wsl(compiler),*flags,*includes]
  if p==adapter:command+=['-include',wsl(extra)]
  command+=['-c',wsl(p),'-o',wsl(target)];run('compile_'+str(index),command);report['objects'].append({'path':str(target.relative_to(out)),'bytes':target.stat().st_size,'sha256':sha(target)});budget.json(manifest,report)
  print(json.dumps({'compiled':len(report['objects']),'total':len(files),'source':p.name,'bytes':target.stat().st_size}),flush=True)
 try:
  pilot=gen/'all_p00.cpp';compile_one(pilot);size=(build/f'{files.index(pilot):02d}_{pilot.stem}.o').stat().st_size;source_bytes=sum(p.stat().st_size for p in files)
  estimate=int(size*source_bytes/pilot.stat().st_size)+8000000
  report['pilot']={'source_bytes':pilot.stat().st_size,'object_bytes':size,'projected_object_and_link_bytes':estimate};budget.json(manifest,report)
  if estimate>32000000 or budget.usage()+estimate>a.workstream_ceiling-2000000:raise ValueError('Pilot projects beyond bounded build reserve')
  for p in files:
   if p!=pilot:compile_one(p)
  exports='fm_start fm_start_overlay fm_step fm_step_record fm_state fm_free fm_last_error fm_digest fm_digest_row fm_set_fuel fm_alloc fm_outs fm_target fm_look fm_sensor_roots fm_sensor_read'.split()
  if 'int fm_set_view(' in (runtime/'src/fm_api.cpp').read_text():exports.append('fm_set_view')
  target=build/'fm-sensors.wasm';command=['wsl.exe','--exec','python3','-c',wrapper,wsl(compiler),*flags,'-fuse-ld=/usr/lib/llvm-18/bin/wasm-ld']+[wsl(out/r['path']) for r in report['objects']]+['-Wl,--no-entry','-Wl,-z,stack-size=8388608','-Wl,--stack-first']+['-Wl,--export='+v for v in exports]+['-o',wsl(target)]
  run('link',command);report['module']={'path':str(target.relative_to(out)),'bytes':target.stat().st_size,'sha256':sha(target),'exports':exports};budget.json(manifest,report)
  run('features',['wsl.exe','--exec','python3','-c',wrapper,'/usr/bin/env','PATH=/usr/lib/llvm-18/bin:/usr/bin:/bin','python3','-I','-B',wsl(runtime/'tools/wasm_features.py'),wsl(target),'--src',wsl(runtime),wsl(gen),wsl(hand),wsl(extra.parent)])
  for path,digest in source_hashes.items():
   if sha(path)!=digest:raise ValueError('Reference source changed during isolated build: '+path)
  report['status']='built-feature-checked';report['pending']='Actual FM state/read-only parity and live signature adapter integration'
 except Exception as exc:report['status']='failed';report['failure']=str(exc);raise
 finally:budget.json(manifest,report);budget.finish()
 print(json.dumps({'status':report['status'],'module':report.get('module'),'pilot':report.get('pilot')}));return 0
if __name__=='__main__':raise SystemExit(main())
