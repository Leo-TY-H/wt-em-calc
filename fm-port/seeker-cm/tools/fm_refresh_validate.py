"""Validate a new immutable FM patch level; retain compressed modules and cleanup plan.

The previous accepted build remains available. This script performs no deletion;
the explicit hash-checked compiler allowlist is reviewed separately in PowerShell.
"""
import argparse,gzip,hashlib,json,os,re,subprocess,time
from pathlib import Path
from common import ROOT,references,sha
def main():
 ap=argparse.ArgumentParser(description=__doc__)
 for key in ('source','references','live'):ap.add_argument('--'+key,type=Path,required=True)
 ap.add_argument('--label',required=True);a=ap.parse_args()
 if not re.fullmatch('[0-9a-f]{8}',a.label):raise ValueError('Module-hash label')
 out=ROOT/'outputs/seeker-cm';_,Budget=references(a.references);suffix='-'+a.label
 reason='Continue the declared S2 FM refresh exception through parity, browser smoke and compressed module retention. No second timing job. Cleanup is limited to the new recorded compiler allowlist after success.'
 budget=Budget(out,'fm-refresh'+suffix,limits={'summary':1000000,'diagnostic':25000000,'total':150000000},reason=reason)
 build_name='fm-export-build'+suffix+'.json';parity_name='fm-export-parity'+suffix+'.json';build=json.loads((out/build_name).read_text())
 if build['status']!='built-feature-checked':raise ValueError('New source did not pass feature checks')
 command=[str(a.references/'.venv/Scripts/python.exe'),'-B',str(ROOT/'fm-port/seeker-cm/tools/fm_export_validate.py'),'--source',str(a.source),'--references',str(a.references),'--live',str(a.live),'--label',a.label,'--workstream-ceiling','150000000','--budget-reason',reason]
 status=subprocess.run(command)
 if status.returncode:raise ValueError('New FM full-fleet parity failed')
 env=os.environ.copy();tools=a.references.parent/'tools';env['PLAYWRIGHT_BROWSERS_PATH']=str(tools/'live-browser/browsers')
 command=['node',str(ROOT/'fm-port/seeker-cm/tools/fm_export_browser.cjs'),str(out),str(a.live),str(a.source),str(tools/'live-browser/node_modules/playwright'),build_name,parity_name]
 process=subprocess.Popen(command,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,env=env);log=out/('fm-export-browser'+suffix+'.jsonl');thread,stats=budget.drain(process.stdout,log);deadline=time.monotonic()+600
 while process.poll() is None:
  if time.monotonic()>deadline:process.kill();process.wait();thread.join();raise ValueError('FM browser deadline')
  time.sleep(.1)
 thread.join();rows=[];errors=[]
 for line in log.read_text().splitlines():
  try:rows.append(json.loads(line))
  except json.JSONDecodeError:errors.append(line[:1000])
 summary=[r for r in rows if r.get('kind')=='summary']
 report={'status':'pass' if process.returncode==0 and len(summary)==1 and summary[0]['cases']==3 and summary[0]['ticks']==144 and summary[0]['failures']==0 and not errors and not stats.get('detail_truncated',False) else 'fail','command':command,'log':stats,'rows':rows,'errors':errors,'source_sha256':sha(ROOT/'fm-port/seeker-cm/tools/fm_export_browser.cjs')}
 if not budget.json(out/('fm-export-browser'+suffix+'.json'),report):raise ValueError('Browser evidence not retained')
 if report['status']!='pass':raise ValueError('FM browser smoke failed')
 module=out/build['module']['path'];raw=module.read_bytes()
 if len(raw)>8000000 or hashlib.sha256(raw).hexdigest()!=build['module']['sha256']:raise ValueError('Built module changed')
 compressed=module.with_suffix('.wasm.gz')
 def write(f):
  with gzip.GzipFile(fileobj=f,mode='wb',mtime=0) as z:z.write(raw)
 if not budget.write(compressed,write,kind='diagnostic'):raise ValueError('Compressed module not retained')
 if gzip.decompress(compressed.read_bytes())!=raw:raise ValueError('Compressed module integrity')
 cleanup={'owner':'seeker-cm','status':'ready_after_success','label':a.label,'root':str(module.parent.resolve()),
  'required_reports':[{'path':name,'sha256':sha(out/name)} for name in (build_name,parity_name,'fm-export-browser'+suffix+'.json')],
  'retained_module':{'path':compressed.relative_to(out).as_posix(),'sha256':sha(compressed),'bytes':compressed.stat().st_size,'raw_sha256':hashlib.sha256(raw).hexdigest()},
  'remove_files':build['objects']+[{'path':module.relative_to(out).as_posix(),'bytes':len(raw),'sha256':hashlib.sha256(raw).hexdigest()}],
  'condition':'All listed reports passed, compressed module equals original, every resolved deletion path is inside this owned build root and matches its recorded hash/size; never delete a directory, link or unknown file.'}
 if not budget.json(out/('fm-refresh-cleanup'+suffix+'.json'),cleanup):raise ValueError('Cleanup evidence incomplete')
 print(json.dumps({'status':'pass','label':a.label,'full_fleet_aircraft':96,'browser_ticks':144,'compressed_module_bytes':compressed.stat().st_size,'cleanup_files':len(cleanup['remove_files']),'cleanup_bytes':sum(r['bytes'] for r in cleanup['remove_files'])}));return budget.finish()
if __name__=='__main__':raise SystemExit(main())
