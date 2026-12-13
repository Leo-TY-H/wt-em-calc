"""Bounded coordinator for the full-fleet FM export correctness/smoke check."""
import argparse,gzip,hashlib,json,re,subprocess,time
from pathlib import Path
from common import ROOT,references,sha

def main():
 ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--source',type=Path,required=True);ap.add_argument('--references',type=Path,required=True);ap.add_argument('--live',type=Path,required=True);ap.add_argument('--label',default='');ap.add_argument('--workstream-ceiling',type=int,default=100000000);ap.add_argument('--budget-reason');a=ap.parse_args()
 if a.label and not re.fullmatch('[0-9a-f]{8}',a.label):raise ValueError('Module-hash label')
 suffix='-'+a.label if a.label else '';report_name='fm-export-parity'+suffix+'.json';build_name='fm-export-build'+suffix+'.json'
 out=ROOT/'outputs/seeker-cm';_,Budget=references(a.references);b=Budget(out,'fm-export-parity'+suffix,limits={'summary':1000000,'diagnostic':25000000,'total':a.workstream_ceiling},reason=a.budget_reason);source=a.source.resolve();manifest=json.loads((source/'page/app/live/fm/manifest.json').read_text());baseline=a.live/'app/live/fm/fm.wasm';retained=out/('fm-baseline'+suffix+'.wasm'+('.gz' if suffix else ''))
 report={'status':'active','scope':'Compare proposed read-only FM exports against installed live module across all 96 initial aircraft and 48 common control ticks, retaining every mismatch. No engagement/performance certification.',
  'baseline_exception':{'purpose':'Preserve one uncommitted live executable while its owned checkout is active','owner':'seeker-cm workstream','allowlist':[str(baseline)],'ceiling_bytes':8000000,'cleanup':'Retain with final FM comparison evidence; no source/runtime/snapshot copies'},'pilot':'First completed unit summary is measured before accepting broad-run evidence; the same case is not repeated.'}
 b.json(out/report_name,report)
 if baseline.stat().st_size>8000000:raise ValueError('Baseline executable ceiling')
 blob=baseline.read_bytes()
 if len(blob)!=manifest['wasm']['bytes'] or hashlib.sha256(blob).hexdigest()!=manifest['wasm']['sha256']:raise ValueError('Live module no longer matches supplied source reference; preserve reference rather than mixing versions')
 if retained.exists():
  previous=gzip.decompress(retained.read_bytes()) if suffix else retained.read_bytes()
  if previous!=blob:raise ValueError('Owned retained baseline differs')
 else:
  def save(f):
   if suffix:
    with gzip.GzipFile(fileobj=f,mode='wb',mtime=0) as z:z.write(blob)
   else:f.write(blob)
  if not b.write(retained,save,kind='diagnostic'):raise ValueError('Baseline not retained')
 report['baseline']={'path':str(retained.relative_to(out)),'sha256':sha(retained),'bytes':retained.stat().st_size,'raw_sha256':hashlib.sha256(blob).hexdigest(),'raw_bytes':len(blob),'encoding':'gzip' if suffix else 'raw'}
 runner=ROOT/'fm-port/seeker-cm/tools/fm_export_check.cjs';command=['node','--expose-gc',str(runner),str(out),str(a.live),str(source),str(retained),build_name];report['command']=command;report['sources']={str(p):sha(p) for p in (runner,Path(__file__),source/'page/app/live/fm-input.js',source/'page/app/live/fm/units.json',out/build_name,out/'fm-input-audit.json')};b.json(out/report_name,report)
 log=out/('fm-export-parity'+suffix+'.jsonl');process=subprocess.Popen(command,stdout=subprocess.PIPE,stderr=subprocess.STDOUT);thread,stats=b.drain(process.stdout,log);deadline=time.monotonic()+2400;last=time.monotonic()
 while process.poll() is None:
  if time.monotonic()>deadline:process.kill();process.wait();thread.join();raise ValueError('FM correctness run exceeded finite time budget')
  if time.monotonic()-last>30:
   done=sum(1 for line in log.read_text(errors='replace').splitlines() if '"kind":"unit"' in line) if log.exists() else 0;print(json.dumps({'completed_units':done}),flush=True);last=time.monotonic()
  time.sleep(.1)
 thread.join();rows=[];diagnostics=[]
 for line in log.read_text().splitlines():
  try:rows.append(json.loads(line))
  except json.JSONDecodeError:diagnostics.append(line[:1000])
 configs=[r for r in rows if r.get('kind')=='configuration'];units=[r for r in rows if r.get('kind')=='unit'];summaries=[r for r in rows if r.get('kind')=='summary']
 if units:
  pilot_bytes=len(json.dumps(units[0]).encode());report['pilot']={'unit':units[0]['id'],'summary_bytes':pilot_bytes,'projected_96_unit_bytes':pilot_bytes*96}
 report.update(exit_code=process.returncode,log=stats,configuration=configs[0] if configs else None,units=units,summary=summaries[-1] if summaries else None,diagnostics=diagnostics,
  status='pass' if process.returncode==0 and len(units)==96 and len(summaries)==1 and summaries[0]['failures']==0 and summaries[0]['ticks']==96*48 and not b.status()['detail_truncated'] else 'fail')
 b.json(out/report_name,report);print(json.dumps({'status':report['status'],'summary':report['summary'],'diagnostics':diagnostics}));return max(b.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
