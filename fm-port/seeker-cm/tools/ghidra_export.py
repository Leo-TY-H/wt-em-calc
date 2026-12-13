"""Bounded read-only current-EXE Ghidra import and selected-function export.

This records a temporary storage exception before launching the local tool.
It never opens the shared mouse-aim project. Scratch is retained for inspection
until an explicit owned-path cleanup and restoration of the default budget.
"""
import argparse,base64,gzip,hashlib,json,os,re,subprocess,threading,time
from pathlib import Path
from common import ROOT,current_pe,references,sha,BINARY_SHA256

def main():
 ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--references',type=Path,required=True);ap.add_argument('--binary',type=Path,required=True);ap.add_argument('--ghidra',type=Path,required=True);ap.add_argument('--jdk',type=Path,required=True);ap.add_argument('--functions',nargs='+',default=['1434006e0','141485310','1414361b0']);ap.add_argument('--retained-ceiling',type=int,default=100000000);ap.add_argument('--retained-reason');ap.add_argument('--decompile-timeout',type=int,default=180);ap.add_argument('--decompile-reason');ap.add_argument('--function-ceiling',type=int,default=400000);ap.add_argument('--function-ceiling-reason');a=ap.parse_args()
 if not 1<=a.function_ceiling<=800000:raise ValueError('Finite function output ceiling')
 if a.function_ceiling>400000 and not a.function_ceiling_reason:raise ValueError('Larger function export requires recorded reason')
 line_ceiling=max(600000,((a.function_ceiling+2)//3)*4+1000)
 if not 1<=a.decompile_timeout<=600:raise ValueError('Per-function decompile timeout ceiling')
 if a.decompile_timeout>180 and not a.decompile_reason:raise ValueError('Longer bounded research attempt requires reason')
 if a.retained_ceiling>100000000 and not a.retained_reason:raise ValueError('Retained budget exception requires a reason')
 if not 1<=len(a.functions)<=16:raise ValueError('Selected function count ceiling')
 pe=current_pe(a.references,a.binary);out=ROOT/'outputs/seeker-cm';_,Budget=references(a.references);stage=out/'ghidra-current-stage'
 prior={};index={'binary_sha256':BINARY_SHA256,'functions':{}}
 if stage.exists():
  prior=json.loads((out/'ghidra-current.json').read_text())
  if prior['program_sha256']!=BINARY_SHA256:raise ValueError('Previous import identity')
  if any((stage/'project').iterdir()):raise ValueError('Owned project is not empty; no overwrite')
  expected_scratch={r['path']:r for r in prior['retained_scratch']}
  actual={p.relative_to(out).as_posix():p for p in stage.rglob('*') if p.is_file()}
  if set(actual)!=set(expected_scratch):raise ValueError('Unknown scratch files; inspect ownership')
  for path,p in actual.items():
   if p.is_symlink() or sha(p)!=expected_scratch[path]['sha256']:raise ValueError('Scratch identity changed')
  history=json.loads(gzip.decompress((out/'ghidra-current-history.json.gz').read_bytes()))
  if not any(r['result']==prior for r in history['runs']):raise ValueError('Preserve prior report/tool evidence before reuse')
 if (out/'ghidra-current-index.json').exists():
  index=json.loads((out/'ghidra-current-index.json').read_text())
  if index['binary_sha256']!=BINARY_SHA256:raise ValueError('Export index identity')
 expected={}
 for value in a.functions:
  address=int(value,16);bounds=pe.function(address)
  if not bounds or bounds[0]!=address:raise ValueError('Expected explicit native function start')
  begin,end=bounds
  if end-begin>131072:raise ValueError('Function byte ceiling')
  expected[format(begin,'x')]={'start':begin,'end':end,'code_sha256':hashlib.sha256(pe.read(begin,end-begin)).hexdigest()}
 reason='Temporary single read-only import of the 133 MB current executable for targeted Ghidra decompilation. Reuse the verified owned empty project/cache; no shared project or persisted program. Retain bounded scratch after native discard and restore the declared retained ceiling. No cleanup bypass.'
 budget=Budget(out,'ghidra-current',limits={'summary':1000000,'diagnostic':25000000,'total':1000000000},reason=reason)
 plan={'owner':'seeker-cm','purpose':'Recover larger current-binary controller functions with local Ghidra','status':'planned','exception':{'total_byte_ceiling':1000000000,'terminate_at_logical_bytes':600000000,'reason':reason,'cleanup_condition':'After native read-only project discard, retain bounded owned cache/logs and restore total limit 100000000. No manual cleanup bypass.'},
  'source_allowlist':[{'path':str(a.binary),'bytes':a.binary.stat().st_size,'sha256':BINARY_SHA256}], 'shared_project':'Not opened','ghidra':str(a.ghidra),'targets':expected,'scratch':str(stage),
  'export_caps':{'functions':16,'one_function_bytes':a.function_ceiling,'total_code_bytes':1000000,'stdout_line_bytes':line_ceiling,'log_bytes':2000000},'timeout_seconds':900,'decompile_timeout_seconds':a.decompile_timeout,'decompile_timeout_reason':a.decompile_reason,
  'batching_reason':'Three authorized workstreams now need adjacent current call chains. Group up to sixteen function addresses in one immutable import; retain the unchanged1 MB total C-code ceiling, per-function400 KB ceiling, binary/code hash checks, scratch monitor and timeout. This reduces repeated imports without changing numerical or acceptance checks.',
  'export_cap_reason':'The named aircraft CM controller 141489de0 exceeded 200000 bytes of decompiled C. Retain that required function within an explicit 400000-byte ceiling; total export cap stays 1 MB and all original instructions are retained.',
  'pilot':'Previous import peaked at 352269178 logical bytes; first current export is measured before accepting the rest.',
  'scratch_reuse':'Previous report/source retained in ghidra-current-history.json.gz; all remaining scratch paths/hashes checked before reuse. No deletion requested.'}
 plan['function_ceiling_reason']=a.function_ceiling_reason
 plan['retained_budget']={'ceiling':a.retained_ceiling,'reason':a.retained_reason or 'Normal repository default'}
 plan['exception']['cleanup_condition']=f'After native read-only project discard, retain bounded owned cache/logs and restore total limit {a.retained_ceiling}. No manual cleanup bypass.'
 if not budget.json(out/'ghidra-current-plan.json',plan):raise ValueError('Plan could not be retained')
 for name in ('project','temp','cache'):(stage/name).mkdir(parents=True,exist_ok=True)
 environment=os.environ.copy();environment['JAVA_HOME']=str(a.jdk)
 environment['JDK_JAVA_OPTIONS']=' '.join(('-Djava.awt.headless=true','-Djava.io.tmpdir='+str(stage/'temp'),'-Dapplication.cachedir='+str(stage/'cache'),'-Dwt.mechanics.timeout='+str(a.decompile_timeout),'-Dwt.mechanics.function.ceiling='+str(a.function_ceiling)))
 script=ROOT/'fm-port/seeker-cm/tools/ExportMechanics.java';command=[str(a.ghidra/'support/analyzeHeadless.bat'),str(stage/'project'),'current-seeker','-import',str(a.binary),'-readOnly','-noanalysis','-max-cpu','1','-scriptPath',str(script.parent),'-postScript',script.name,BINARY_SHA256,*[f'{r["start"]:x}:{r["end"]:x}' for r in expected.values()],'-scriptlog',str(stage/'script.log'),'-log',str(stage/'application.log')]
 plan['command']=command;plan['script_sha256']=sha(script);plan['status']='running';budget.json(out/'ghidra-current-plan.json',plan)
 process=subprocess.Popen(command,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,env=environment,creationflags=subprocess.CREATE_NO_WINDOW|subprocess.CREATE_NEW_PROCESS_GROUP)
 result={'functions':{},'program_sha256':None,'errors':[],'failed_functions':{},'omitted_log_bytes':0};log=bytearray();code_total=0
 def read_output():
  nonlocal code_total
  try:
   while True:
    line=process.stdout.readline(line_ceiling+1)
    if not line:break
    if len(line)>line_ceiling:result['errors'].append('Oversized tool output line');continue
    text=line.decode('utf-8',errors='replace').strip()
    failure=re.search(r'WT_FAILED ([0-9a-fA-F]+) (.*)',text)
    if failure:
     key,message=failure.groups();result['failed_functions'][format(int(key,16),'x')]=message[:1000]
     print(json.dumps({'decompile_failed':key,'cause':message[:1000]}),flush=True)
    code=re.search(r'WT_CODE ([0-9a-fA-F]+) ([0-9a-fA-F]+) ([0-9a-f]{64}) ([A-Za-z0-9+/=]+)',text)
    if code:
     start,end,h,encoded=code.groups();key=format(int(start,16),'x');record=expected.get(key)
     if not record or int(end,16)!=record['end'] or h!=record['code_sha256']:raise ValueError('Ghidra memory bytes differ from original function')
     raw=base64.b64decode(encoded,validate=True);code_total+=len(raw)
     if len(raw)>a.function_ceiling or code_total>1000000:raise ValueError('Export byte ceiling')
     target=out/'decompile'/(key+'.c.gz')
     def write_code(f):
      with gzip.GzipFile(fileobj=f,mode='wb',mtime=0) as z:z.write(raw)
     if not budget.write(target,write_code,kind='diagnostic'):raise ValueError('Required decompile export not retained')
     result['functions'][key]={'end':end,'native_code_sha256':h,'code_bytes':len(raw),'c_sha256':hashlib.sha256(raw).hexdigest(),'path':target.relative_to(out).as_posix()}
     print(json.dumps({'decompiled':key,'code_bytes':len(raw)}),flush=True)
     continue
    program=re.search(r'WT_PROGRAM ([0-9a-f]{64})',text)
    if program:result['program_sha256']=program.group(1)
    if 'WT_BEGIN ' in text:print(text[-180:],flush=True)
    remaining=max(0,2000000-len(log));log.extend(line[:remaining]);result['omitted_log_bytes']+=max(0,len(line)-remaining)
  except Exception as exc:result['errors'].append(str(exc))
  finally:process.stdout.close()
 thread=threading.Thread(target=read_output);thread.start();deadline=time.monotonic()+900;last=time.monotonic();peak=0;stop_reason=None
 while process.poll() is None:
  logical=0
  for p in out.rglob('*'):
   try:
    if p.is_file():logical+=p.stat().st_size
   except FileNotFoundError:pass # Ghidra discards its transient project itself.
  peak=max(peak,logical)
  if logical>=600000000:stop_reason='Owned tool scratch reached the predeclared termination threshold'
  if time.monotonic()>deadline:stop_reason='Finite import/decompile deadline'
  if result['errors']:stop_reason='Required export reader failed'
  if stop_reason:
   subprocess.run(['taskkill','/PID',str(process.pid),'/T','/F'],capture_output=True,timeout=15);process.wait(timeout=15);break
  if time.monotonic()-last>30:print(json.dumps({'ghidra_running':True,'exported_functions':len(result['functions']),'logical_bytes':logical}),flush=True);last=time.monotonic()
  time.sleep(.1)
 thread.join(timeout=15)
 if thread.is_alive():result['errors'].append('Output reader did not finish')
 if stop_reason:result['errors'].append(stop_reason)
 budget.write(out/'ghidra-current.log',lambda f:f.write(log),kind='diagnostic')
 complete=process.returncode==0 and result['program_sha256']==BINARY_SHA256 and set(result['functions'])==set(expected) and not result['errors'] and not result['failed_functions']
 result.update(status='pass' if complete else 'incomplete',returncode=process.returncode,peak_observed_logical_bytes=peak,command=command,scope='Decompiler output is research evidence; original instructions and datamine remain authority. No simulator correctness claim.',source_sha256=sha(Path(__file__)),scratch_cleanup='pending owned-path inspection',storage_exception=plan['exception'])
 result['detail_truncated']=bool(result['omitted_log_bytes'])
 result['retained_scratch']=[{'path':p.relative_to(out).as_posix(),'bytes':p.stat().st_size,'sha256':sha(p)} for p in sorted(stage.rglob('*')) if p.is_file()]
 result['scratch_cleanup']='No manual cleanup attempted. Native read-only import discarded its program; bounded remaining files retained.'
 result['project_empty']=not any((stage/'project').iterdir())
 if not result['project_empty']:result['errors'].append('Transient project remains; storage exception not closed');complete=False;result['status']='incomplete'
 index['functions'].update(result['functions']);budget.json(out/'ghidra-current-index.json',index)
 budget.json(out/'ghidra-current.json',result)
 logical=sum(p.stat().st_size for p in out.rglob('*') if p.is_file())
 if logical<a.retained_ceiling:
  budget=Budget(out,'ghidra-current',limits={'summary':1000000,'diagnostic':25000000,'total':a.retained_ceiling},reason=a.retained_reason or 'Read-only import completed; retain documented small scratch and restore normal 100 MB workstream cap.')
  result['default_total_budget_restored']=a.retained_ceiling==100000000;result['retained_total_budget_restored']=a.retained_ceiling;result['generated_logical_bytes_after_import']=logical;budget.json(out/'ghidra-current.json',result)
 else:result['errors'].append('Retained outputs still exceed normal budget');result['status']='incomplete';complete=False;budget.json(out/'ghidra-current.json',result)
 print(json.dumps({k:v for k,v in result.items() if k in ('status','returncode','errors','peak_observed_logical_bytes','project_empty')}));return max(budget.finish(),not complete)
if __name__=='__main__':raise SystemExit(main())
