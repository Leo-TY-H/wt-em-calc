"""Refresh this workstream's bounded patch, source/evidence hashes and handoff.

No commit/push, solver run, cleanup or shared-source mutation. Only the explicit
owned source allowlist is staged. Existing acceptance reports are preserved.
"""
import ast,ctypes,hashlib,json,os,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha

def allocation(path):
 if os.name!='nt':return path.stat().st_blocks*512
 from ctypes import wintypes as w
 class Standard(ctypes.Structure):
  _fields_=[('allocation',ctypes.c_longlong),('end',ctypes.c_longlong),('links',w.DWORD),('delete',w.BOOLEAN),('directory',w.BOOLEAN)]
 kernel=ctypes.WinDLL('kernel32',use_last_error=True)
 kernel.CreateFileW.argtypes=[w.LPCWSTR,w.DWORD,w.DWORD,w.LPVOID,w.DWORD,w.DWORD,w.HANDLE];kernel.CreateFileW.restype=w.HANDLE
 kernel.GetFileInformationByHandleEx.argtypes=[w.HANDLE,ctypes.c_int,w.LPVOID,w.DWORD];kernel.GetFileInformationByHandleEx.restype=w.BOOL
 kernel.CloseHandle.argtypes=[w.HANDLE]
 handle=kernel.CreateFileW(str(path),0,7,None,3,0,None)
 if handle==w.HANDLE(-1).value:raise ctypes.WinError(ctypes.get_last_error())
 try:
  info=Standard()
  if not kernel.GetFileInformationByHandleEx(handle,1,ctypes.byref(info),ctypes.sizeof(info)):raise ctypes.WinError(ctypes.get_last_error())
  return info.allocation
 finally:kernel.CloseHandle(handle)

def main():
 ref=Path(sys.argv[1]);out=ROOT/'outputs/seeker-cm';src=ROOT/'fm-port/seeker-cm';_,Budget=references(ref);budget=Budget(out,'handoff')
 manifest=json.loads((out/'manifest.json').read_text());checks={};commands=[]
 def run(args,cwd=ROOT):
  r=subprocess.run(args,cwd=cwd,capture_output=True,timeout=120)
  commands.append({'command':args,'cwd':str(cwd),'code':r.returncode,'stderr':r.stderr.decode(errors='replace')[-2000:]})
  if r.returncode:raise ValueError(commands[-1])
  return r.stdout
 if run(['git','branch','--show-current']).decode().strip()!='codex/seeker-cm':raise ValueError('Wrong worktree branch')
 revision=run(['git','rev-parse','HEAD']).decode().strip()
 if revision!=manifest['source_revision']:raise ValueError('Base revision changed; review before refreshing')
 if sha(manifest['binary_path'])!=manifest['binary_sha256']:raise ValueError('Executable changed')
 owned=['.gitignore','REPORT.md','fm-port/seeker-cm']
 files=[ROOT/'.gitignore',ROOT/'REPORT.md']+sorted(p for p in src.rglob('*') if p.is_file())
 if any(p.is_symlink() or p.suffix not in ('.h','.cpp','.py','.cjs','.ps1','.java','.md','.patch','') for p in files):raise ValueError('Unexpected owned source artifact')
 syntax=0
 for p in files:
  if p.suffix=='.py':ast.parse(p.read_text(encoding='utf-8'),str(p));syntax+=1
 new_suites=['weapon','dispersion','geometry','emitter-frame','launch-record','request','rocket-signature','engine-observation','lifetime'];suite_results={}
 for name in new_suites:
  doc=json.loads((out/(name+'-validation.json')).read_text())
  if doc['status']!='pass':raise ValueError('Unaccepted suite '+name)
  for name_,digest in doc.get('sources',{}).items():
   if sha(ROOT/name_)!=digest:raise ValueError('Source changed after comparison: '+name_)
  suite_results[name]={'cases':doc['cases'],'status':doc['status'],'report_sha256':sha(out/(name+'-validation.json'))}
 motor=json.loads((out/'cm-motors.json').read_text())
 if motor['status']!='complete' or sha(out/'cm-motors.bin')!=motor['packet_sha256']:raise ValueError('Current motor packets incomplete')
 for name_,digest in motor['sources'].items():
  if sha(ROOT/name_)!=digest:raise ValueError('Motor loader source changed: '+name_)
 run(['git','add','--',*owned]);run(['git','diff','--cached','--check']);run(['git','diff','--check'])
 staged=run(['git','diff','--cached','--name-only','-z']).decode().split('\0')
 if any(n and n not in owned[:2] and not n.startswith('fm-port/seeker-cm/') for n in staged):raise ValueError('Staged changes outside ownership')
 patch=run(['git','diff','--cached','--binary','--',*owned])
 if not budget.write(out/'handoff.patch',lambda f:f.write(patch),kind='diagnostic'):raise ValueError('Patch not retained')
 run(['git','apply','--reverse','--check',str(out/'handoff.patch')])
 transfer=ref.parent/'_cloud_transfer/fm-src-current'
 run(['git','apply','--check',str(src/'integration.patch')],transfer/'page')
 sources=[]
 for p in files:
  rel=p.relative_to(ROOT).as_posix();data=p.read_bytes();indexed=run(['git','show',':'+rel])
  ending='unchanged'
  if data!=indexed:
   # The repository explicitly normalizes text to LF. Preserve the tested
   # generated source bytes and record a reversible, uniform CRLF conversion;
   # reject every other difference, including mixed line endings.
   attrs=run(['git','check-attr','text','eol','--',rel]).decode()
   if ': eol: lf' not in attrs or data.count(b'\r\n')!=data.count(b'\n') or data.replace(b'\r\n',b'\n')!=indexed:
    raise ValueError('Staged source differs beyond uniform repository LF normalization: '+rel)
   ending='working CRLF; index LF; reconstruct by LF to CRLF'
  sources.append({'path':rel,'logical_bytes':len(data),'allocated_bytes':allocation(p),'sha256':hashlib.sha256(data).hexdigest(),
    'crlf_count':data.count(b'\r\n'),'lf_count':data.count(b'\n'),'line_ending_reconstruction':ending,'staged_content_sha256':hashlib.sha256(indexed).hexdigest()})
 # The patch embeds all unique owned source. Per-file outputs are referenced,
 # never duplicated into a new checkpoint or archive.
 checks={'status':'pass','python_syntax_files':syntax,'source_files':len(sources),'continuation_suites':suite_results,
  'commands':[r for r in commands if r['command'][:2]!=['git','show']],
  'scope':'Hash/syntax/patch checks; no repeated solver/benchmark run. Prior component and FM checks retain their original boundaries.'}
 if not budget.json(out/'handoff-check.json',checks):raise ValueError('Check report not retained')
 ghidra=json.loads((out/'ghidra-current.json').read_text())
 manifest.update({'status':'active; integration incomplete','source_revision':revision,'source_dirty_patch':'handoff.patch',
  'patch_sha256':hashlib.sha256(patch).hexdigest(),'patch_bytes':len(patch),'sources':sources,'source_bytes_total':sum(r['logical_bytes'] for r in sources),
  'scratch_files':ghidra['retained_scratch'],'cleanup_review':'Automatic approval review rejected removal with only blocked by policy. Scratch retained; no alternate deletion attempted.',
  'evidence_omissions':['Full scene/lock-manager, parent dispenser/lifecycle and radar-state integration remains incomplete',
    'Actual game thread arithmetic mode and complete runtime global/seed initialization remain unverified',
    'No complete integrated browser tick-performance evidence'],
  'capture_requirement':'Removed by user. Executable/datamine are mechanics authority; no capture request or completion dependency.',
  'ghidra':'Selected current functions exported using local 11.0.3 headless importer; historical project untouched. Export/code hashes in ghidra-current.json.'})
 # Count bytes added to source relative to base, not whole modified .gitignore.
 baseline=0
 for rel in ('.gitignore','REPORT.md'):
  r=subprocess.run(['git','show',revision+':'+rel],cwd=ROOT,capture_output=True)
  if r.returncode==0:baseline+=len(r.stdout)
 manifest['source_bytes_added']=manifest['source_bytes_total']-baseline
 manifest['validation']['continuation_suites']=suite_results
 manifest['validation']['continuation_cases_per_target']=sum(v['cases'] for v in suite_results.values())
 refresh=json.loads((out/'fm-source-refresh.json').read_text())
 if refresh['new_export_parity']!='pass':raise ValueError('Current FM source refresh incomplete')
 manifest['fm_source_levels']=refresh
 manifest['validation']['current_fm_reports']=refresh['reports']
 manifest['validation']['current_fm_module_sha256']=refresh['new_export_module']['sha256']
 manifest['validation']['current_fm_live_baseline']='a38656b88cf149c9f1460c5ca8a688b6abea51c9c1edb77a4d60d8b5df0f6c77'
 manifest['commands']['handoff']=['python','-B','fm-port/seeker-cm/tools/handoff.py',str(ref)]
 def records():
  result=[]
  for p in sorted(out.rglob('*')):
   if not p.is_file() or p.name in ('manifest.json','.benchmark-output.json','.benchmark-output.lock'):continue
   if p.is_symlink():raise ValueError('Output link requires review')
   result.append({'path':p.relative_to(out).as_posix(),'logical_bytes':p.stat().st_size,'allocated_bytes':allocation(p),'sha256':sha(p)})
  return result
 manifest['retained_paths']=records()
 # Totals include the manifest and mutable budget ledger. Iterate only compact
 # metadata to resolve its own byte-length; no test or numerical work repeats.
 for _ in range(8):
  present=[p for p in out.rglob('*') if p.is_file()]
  logical=sum(p.stat().st_size for p in present);allocated=sum(allocation(p) for p in present)
  old=(manifest.get('generated_logical_bytes'),manifest.get('generated_allocated_bytes'))
  manifest.update(generated_logical_bytes=logical,generated_allocated_bytes=allocated,generated_bytes_added_since_previous_checkpoint=logical-87152739)
  if not budget.json(out/'manifest.json',manifest):raise ValueError('Manifest incomplete')
  if old==(logical,allocated):break
 else:raise ValueError('Manifest byte accounting did not converge')
 # Verify hashes after packaging, including every retained source and evidence.
 for r in sources:
  if sha(ROOT/r['path'])!=r['sha256']:raise ValueError('Source changed during handoff')
 for r in manifest['retained_paths']:
  if sha(out/r['path'])!=r['sha256']:raise ValueError('Evidence changed during handoff: '+r['path'])
 result={'sources':len(sources),'retained_paths':len(manifest['retained_paths']),'source_bytes_added':manifest['source_bytes_added'],
  'generated_logical_bytes':manifest['generated_logical_bytes'],'generated_allocated_bytes':manifest['generated_allocated_bytes'],
  'bytes_added_since_previous_checkpoint':manifest['generated_bytes_added_since_previous_checkpoint'],'scratch_bytes':sum(r['bytes'] for r in manifest['scratch_files']),
  'patch_sha256':manifest['patch_sha256'],'continuation_cases_per_target':manifest['validation']['continuation_cases_per_target'],'status':'pass'}
 print(json.dumps(result));return budget.finish()
if __name__=='__main__':raise SystemExit(main())
