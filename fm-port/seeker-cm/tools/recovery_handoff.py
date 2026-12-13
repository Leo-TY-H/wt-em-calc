"""Consolidate recovery-only handoff; refuse unresolved PARTIAL checklist rows.

No numerical tests, builds, benchmarks, live integration, commits or pushes.
Historical handoff.patch/manifest.json remain available at their original paths.
"""
import ast,hashlib,json,re,subprocess,sys
from pathlib import Path
from common import ROOT,references,sha,BINARY_SHA256
from handoff import allocation
from recovery_coverage import checklist

def main():
 ref=Path(sys.argv[1]);stopped='--stopped-by-user' in sys.argv[2:];out=ROOT/'outputs/seeker-cm';src=ROOT/'fm-port/seeker-cm';_,Budget=references(ref);budget=Budget(out,'recovery-handoff')
 mechanisms=checklist(src/'specs/MECHANICS-RECOVERY.md')
 partial=[r for r in mechanisms if r['status']=='PARTIAL']
 if partial and not stopped:raise ValueError('Recovery stop condition is not satisfied')
 coverage=json.loads((out/'coverage-recovery.json').read_text())
 if coverage['mechanisms']!=mechanisms:raise ValueError('Coverage is stale')
 if not coverage['stop_condition_satisfied'] and not (stopped and coverage.get('stopped_by_user')):raise ValueError('Completion gate not satisfied and no explicit user-stop checkpoint requested')
 prior=json.loads((out/'manifest.json').read_text());ghidra=json.loads((out/'ghidra-current.json').read_text())
 if not ghidra.get('project_empty'):raise ValueError('Recovery import still active or project remains')
 commands=[]
 def run(args,cwd=ROOT):
  result=subprocess.run(args,cwd=cwd,capture_output=True,timeout=120)
  if args[:2]!=['git','show']:commands.append({'command':args,'cwd':str(cwd),'code':result.returncode,'stderr':result.stderr.decode(errors='replace')[-2000:]})
  if result.returncode:raise ValueError(str(args)+': '+result.stderr.decode(errors='replace')[-2000:])
  return result.stdout
 if run(['git','branch','--show-current']).decode().strip()!='codex/seeker-cm':raise ValueError('Ownership branch changed')
 revision=run(['git','rev-parse','HEAD']).decode().strip()
 if revision!=prior['source_revision'] or sha(prior['binary_path'])!=BINARY_SHA256:raise ValueError('Authority changed')
 files=[ROOT/'.gitignore',ROOT/'REPORT.md']+sorted(p for p in src.rglob('*') if p.is_file())
 allowed={'.h','.cpp','.py','.cjs','.ps1','.java','.md','.patch','.json'}
 if any(p.is_symlink() or p.suffix not in allowed and p.name!='.gitignore' for p in files):raise ValueError('Unexpected source artifact')
 if not (src/'specs/CONTINUATION.md').is_file():raise ValueError('Missing self-contained continuation prompt')
 syntax=0
 for p in files:
  if p.suffix=='.py':ast.parse(p.read_text(encoding='utf-8'),str(p));syntax+=1
  if p.suffix=='.json':json.loads(p.read_text())
 # Inspect and stage only this owned workstream. Generated outputs stay ignored.
 owned=['.gitignore','REPORT.md','fm-port/seeker-cm']
 run(['git','add','--',*owned])
 nested_context=[]
 for args in (['git','diff','--cached','--check'],['git','diff','--check']):
  result=subprocess.run(args,cwd=ROOT,capture_output=True,timeout=120)
  lines=result.stdout.decode(errors='replace').splitlines()
  if result.returncode:
   # A nested unified diff must represent an unchanged empty source line by
   # one ASCII space. Accept only that required grammar, then check both
   # nested patches against their actual read-only source trees below.
   if result.returncode!=2 and result.returncode!=1:raise ValueError('Whitespace command failed')
   if not lines or len(lines)%2:raise ValueError('Unexpected whitespace diagnostic')
   for i in range(0,len(lines),2):
    m=re.fullmatch(r'(fm-port/seeker-cm/.*\.patch):(\d+): trailing whitespace\.',lines[i])
    if not m or (ROOT/m[1]).read_text().splitlines()[int(m[2])-1]!=' ':raise ValueError('\n'.join(lines))
    nested_context.append({'path':m[1],'line':int(m[2]),'reason':'Required unified-diff blank context marker'})
  commands.append({'command':args,'code':result.returncode,'required_nested_patch_context_lines':len(lines)//2})
 transfer=ref.parent/'_cloud_transfer/fm-src-current'
 nested_targets={'integration.patch':transfer/'page','ir_fm_integration_resources.patch':transfer/'port'}
 if set(p.name for p in src.glob('*.patch'))!=set(nested_targets):raise ValueError('Unreviewed nested patch')
 for name,target in nested_targets.items():run(['git','apply','--check',str(src/name)],target)
 staged=set(run(['git','diff','--cached','--name-only','-z']).decode().strip('\0').split('\0'))
 if any(n not in owned[:2] and not n.startswith('fm-port/seeker-cm/') for n in staged):raise ValueError('Foreign staged changes')
 sources=[]
 for p in files:
  rel=p.relative_to(ROOT).as_posix();data=p.read_bytes();indexed=run(['git','show',':'+rel])
  if data!=indexed and (data.count(b'\r\n')!=data.count(b'\n') or data.replace(b'\r\n',b'\n')!=indexed):raise ValueError('Index differs beyond uniform LF normalization: '+rel)
  sources.append({'path':rel,'logical_bytes':len(data),'allocated_bytes':allocation(p),'sha256':hashlib.sha256(data).hexdigest(),'staged_sha256':hashlib.sha256(indexed).hexdigest(),'working_line_endings':'CRLF' if b'\r\n' in data else 'LF'})
 patch=run(['git','diff','--cached','--binary','--',*owned]);patch_path=out/'handoff-recovery.patch'
 if len(patch)>10000000:raise ValueError('Finite recovery patch ceiling')
 assert budget.write(patch_path,lambda f:f.write(patch),kind='diagnostic')
 run(['git','apply','--reverse','--check',str(patch_path)])
 # Report historical acceptance with source drift explicitly; never rerun it
 # or make the handoff depend on promoting current implementation to accepted.
 historical=[]
 for p in sorted(out.glob('*validation.json')):
  doc=json.loads(p.read_text());changed=[]
  for path,digest in doc.get('sources',{}).items():
   f=ROOT/path
   if not f.is_file() or sha(f)!=digest:changed.append(path)
  historical.append({'path':p.name,'sha256':sha(p),'status':doc.get('status'),'cases':doc.get('cases'),'current_source_differences':changed,'scope':'Historical report only; not current connected implementation acceptance'})
 input_report_drift=[]
 candidates=set(out.glob('*properties.json'))|set(out.glob('*inputs.json'))|set(out.glob('*globals.json'))|{out/'cm-motors.json'}
 for p in sorted(candidates):
  if not p.is_file():continue
  doc=json.loads(p.read_text());changed=[]
  for path,digest in doc.get('sources',{}).items():
   f=ROOT/path
   if not f.is_file() or sha(f)!=digest:changed.append(path)
  if changed:input_report_drift.append({'path':p.name,'sha256':sha(p),'current_source_differences':changed})
 check={'status':'pass','scope':'Source syntax, identity, ownership and patch integrity only; no numerical or browser validation','source_files':len(sources),'python_syntax_files':syntax,'commands':commands,'historical_validation':historical,'original_input_report_source_drift':input_report_drift,'nested_patch_blank_context':nested_context,'packaging_failure_history':[{'stage':'initial git diff --check','cause':'Required blank context markers inside the proposed FM patch were reported as trailing whitespace','resolution':'Recognize only that exact patch grammar and independently git-apply --check both proposed patches against their read-only targets; ordinary source whitespace checks remain enforced'}]}
 assert budget.json(out/'recovery-handoff-check.json',check)
 excluded={'recovery-manifest.json','.benchmark-output.json','.benchmark-output.lock'}
 retained=[]
 for p in sorted(out.rglob('*')):
  if not p.is_file() or p.name in excluded:continue
  if p.is_symlink():raise ValueError('Unreviewed evidence link')
  retained.append({'path':p.relative_to(out).as_posix(),'logical_bytes':p.stat().st_size,'allocated_bytes':allocation(p),'sha256':sha(p)})
 blocked=[r for r in mechanisms if r['status']=='BLOCKED']
 report={'owner':'seeker-cm','task':'mechanics recovery handoff','status':'final; recovery incomplete' if blocked else 'final; recovery complete','stop_condition_satisfied':True,'blocked_mechanisms':blocked,'source_revision':revision,'branch':'codex/seeker-cm','binary_path':prior['binary_path'],'binary_sha256':BINARY_SHA256,'resource_version':coverage['resource_version'],'source_dirty_patch':patch_path.name,'patch_sha256':sha(patch_path),'patch_bytes':len(patch),'sources':sources,'source_logical_bytes':sum(r['logical_bytes'] for r in sources),'source_allocated_bytes':sum(r['allocated_bytes'] for r in sources),'retained_paths':retained,'scratch_files':ghidra['retained_scratch'],'budget':{'summary':1000000,'diagnostic_compressed':25000000,'workstream':150000000,'exception_record':'connected-mechanisms-plan.json'},'historical_checkpoint':'manifest.json and handoff.patch retained unchanged; their acceptance applies only at recorded boundaries','milestones':{'recovery':coverage['status'],'implementation':'Incomplete; substantial unvalidated drafts retained','validation':'Historical component and FM reports; current connected checks not run','live_integration':'Separate future milestone; no LIVE/PERF/UI patch applied'},'evidence_omissions':['No engagement captures by explicit user instruction; not a completion dependency','No current connected numerical/browser acceptance or tick-budget measurement','Decompiler output is research evidence; original executable bytes and loaded datamine retain authority'],'cleanup_condition':'Preserve source patch, input identities, recovery evidence, historical acceptance and minimal FM modules until explicitly superseded. Bounded Ghidra scratch retained after prior automatic cleanup rejection; no bypass.','command':['python','-B','fm-port/seeker-cm/tools/recovery_handoff.py',str(ref)]}
 report['evidence_omissions'].extend(['Some retained loader reports have source hashes predating current tool revisions; exact differences are listed in recovery-handoff-check.json. No loader replay was run at this stop.','The extended680-target FX callback graph was console-only, not durably retained; remaining RNG closure is not accepted.'])
 if stopped:
  report['stopped_by_user']=True
  report['stop_instruction']='collect findings and stop'
  report['stop_condition_satisfied']=coverage['stop_condition_satisfied']
  report['unresolved_mechanisms']=partial+blocked
  report['status']='final stopped checkpoint; recovery incomplete' if partial or blocked else 'final; recovery complete'
  report['command'].append('--stopped-by-user')
 baseline=0
 for path in ('.gitignore','REPORT.md'):
  r=subprocess.run(['git','show',revision+':'+path],cwd=ROOT,capture_output=True)
  if r.returncode==0:baseline+=len(r.stdout)
 report['source_bytes_added']=report['source_logical_bytes']-baseline
 for _ in range(8):
  present=[p for p in out.rglob('*') if p.is_file()];logical=sum(p.stat().st_size for p in present);allocated=sum(allocation(p) for p in present)
  old=(report.get('generated_logical_bytes'),report.get('generated_allocated_bytes'));report.update(generated_logical_bytes=logical,generated_allocated_bytes=allocated,generated_bytes_added_since_historical_handoff=logical-prior['generated_logical_bytes'])
  encoded=(json.dumps(report,separators=(',',':'))+'\n').encode()
  if len(encoded)+(out/'recovery-handoff-check.json').stat().st_size>1000000:raise ValueError('Combined summary ceiling')
  assert budget.write(out/'recovery-manifest.json',lambda f:f.write(encoded),kind='summary')
  if old==(logical,allocated):break
 else:raise ValueError('Byte accounting did not converge')
 for r in sources:
  if sha(ROOT/r['path'])!=r['sha256']:raise ValueError('Source changed during handoff')
 for r in retained:
  if sha(out/r['path'])!=r['sha256']:raise ValueError('Evidence changed during handoff: '+r['path'])
 print(json.dumps({k:report[k] for k in ('status','source_bytes_added','generated_logical_bytes','generated_allocated_bytes','generated_bytes_added_since_historical_handoff','patch_bytes','patch_sha256')}));return budget.finish()
if __name__=='__main__':raise SystemExit(main())
