"""Rebuild current isolated components and replay retained original answers.

No game executable, game process, new oracle corpus or timing job is used.
Gzipped evidence is expanded only for one native replay, then removed. Every
original corpus hash and exact case count is checked before accepting a result.
"""
import argparse,gzip,hashlib,json,os,subprocess
from pathlib import Path
from common import ROOT,references,sha
from validate import wsl

NAMES=('sun','aircraft','band','candidate','classification','cloud','designation',
 'engine','filter','finite','frame','inventory','modes','observation','program',
 'radar-frame','random','rcs','thermal')

def main():
 ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--references',type=Path,required=True);a=ap.parse_args()
 out=ROOT/'outputs/seeker-cm';_,Budget=references(a.references);budget=Budget(out,'component-replay-checkpoint')
 rows=[];scratch=out/'component-replay-temp'
 if scratch.exists():raise ValueError('Owned replay scratch already exists; inspect before reuse')
 scratch.mkdir();failures=[];env=os.environ.copy();env['PLAYWRIGHT_BROWSERS_PATH']=str(a.references.parent/'tools/live-browser/browsers')
 try:
  for name in NAMES:
   path=out/(name+'-validation.json');prior=json.loads(path.read_text())
   if prior.get('status')!='pass':raise ValueError('Prior evidence is not accepted: '+name)
   checks=prior['checks'];native=checks['native']['command'].copy();temps=[];native_data={};compressed=False
   for index,key in ((3,'input_sha256'),(4,'answer_sha256')):
    # wsl executable is argument 2; original fixtures/answers follow it.
    original=Path(native[index].replace('/mnt/c/','C:/').replace('/mnt/d/','D:/'))
    source=original if original.exists() else Path(str(original)+'.gz')
    raw=source.read_bytes() if original.exists() else gzip.decompress(source.read_bytes())
    if hashlib.sha256(raw).hexdigest()!=prior[key]:raise ValueError(name+' retained '+key+' mismatch')
    if not raw:raise ValueError(name+' empty corpus')
    if len(raw)%prior['cases']:raise ValueError('Partial reference record '+name)
    native_data[index]=(original.name,raw,len(raw)//prior['cases'])
    compressed=compressed or not original.exists()
   row={'component':name,'cases':prior['cases'],'reference_report_sha256':sha(path),'reference_source_changes':[], 'checks':{}}
   source_hashes=prior.get('sources',prior.get('source_hashes'))
   if not source_hashes:raise ValueError('Missing reference source hash manifest '+name)
   row['current_source_sha256']={rel:sha(ROOT/rel) for rel in source_hashes}
   for rel,h in source_hashes.items():
    source=ROOT/rel
    if sha(source)!=h:row['reference_source_changes'].append({'path':rel,'reference_sha256':h,'current_sha256':sha(source)})
   for label,args in [('native_build',checks['native_build']['command']),('native',native),('wasm_build',checks['wasm_build']['command']),('wasm_node_browser',checks['wasm_node_browser']['command'])]:
    args=list(args)
    if args[0]=='wsl.exe' and args[1]=='--':args[1]='--exec'
    if label=='native' and compressed:
     parts=[]
     for start in range(0,prior['cases'],4096):
      stop=min(start+4096,prior['cases'])
      for index,(filename,data,stride) in native_data.items():
       destination=scratch/filename;chunk=data[start*stride:stop*stride]
       if not budget.write(destination,lambda f,d=chunk:f.write(d),kind='diagnostic'):raise ValueError('Required replay chunk was not retained')
       if destination not in temps:temps.append(destination)
       args[index]=wsl(destination)
      result=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180)
      parts.append({'first_case':start,'cases':stop-start,'code':result.returncode,'stdout':result.stdout[-1000:],'stderr':result.stderr[-1000:]})
      if result.returncode:break
     row['checks'][label]={'command':args,'code':result.returncode,'parts':parts}
    else:
     result=subprocess.run(args,capture_output=True,text=True,env=env,timeout=180)
     row['checks'][label]={'command':args,'code':result.returncode,'stdout':result.stdout[-4000:],'stderr':result.stderr[-4000:]}
    if result.returncode:failures.append({'component':name,'check':label});break
    if label=='wasm_node_browser':
     data=json.loads(result.stdout.strip().splitlines()[-1])
     for target in ('node','chromium'):
      if data[target]['cases']!=prior['cases'] or data[target]['mismatches']!=0:raise ValueError('Replay count/result '+name+'/'+target)
   rows.append(row)
   if not budget.json(out/'component-replay.json',{'status':'incomplete','components':rows,'failures':failures,'scope':'Grouped replay is still running; this is a progress checkpoint, not acceptance'}):raise ValueError('Replay progress evidence could not be retained')
   for p in temps:p.unlink(missing_ok=True)
   print(json.dumps({'component':name,'cases':prior['cases'],'status':'pass' if all(v['code']==0 for v in row['checks'].values()) and len(row['checks'])==4 else 'fail'}),flush=True)
 finally:
  # These are the only temporary paths this invocation can have created.
  for p in scratch.iterdir():
   if p.is_file() and p.name in {n+s for n in NAMES for s in ('-fixtures.bin','-expected.bin')}:p.unlink()
  scratch.rmdir()
 report={'status':'pass' if not failures and len(rows)==len(NAMES) else 'fail','components':rows,'failures':failures,
  'scope':'Current source rebuild against retained original-instruction answers on native/Node/Chromium. No new engagement evidence, timing result, or acceptance of excluded native paths.',
  'source_sha256':sha(Path(__file__)),'scratch_remaining':[],
  'resolved_harness_failures':[{'cause':'Initial simultaneous Sun decompression exceeded the writer headroom after its reserved ledger bytes; missing expected file then exposed a cleanup error','fix':'Replay all cases in bounded native chunks; check every required write and remove only owned files. Node/Chromium still compare the complete corpus. No acceptance was claimed for the failed attempt.'},{'cause':'The historical thermal report calls its source manifest source_hashes rather than sources; the initial coordinator stopped after 18 successful components','fix':'Require and read either explicit schema; retain progress after every component so a later coordinator failure cannot discard completed evidence.'}],
  'budget_status':budget.status()}
 budget.json(out/'component-replay.json',report);print(json.dumps({'status':report['status'],'components':len(rows),'cases':sum(r['cases'] for r in rows),'failures':failures}));return max(budget.finish(),report['status']!='pass')
if __name__=='__main__':raise SystemExit(main())
