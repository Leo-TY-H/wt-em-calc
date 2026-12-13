"""One bounded installed physmat resource for native CM auxiliary arrays."""
import argparse,gzip,hashlib,json,subprocess,time
from pathlib import Path
from common import ROOT,references,sha
def main():
 ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--references',type=Path,required=True);ap.add_argument('--game',type=Path,required=True);a=ap.parse_args();out=ROOT/'outputs/seeker-cm';_,Budget=references(a.references)
 plan=json.loads((out/'connected-mechanisms-plan.json').read_text());ledger=json.loads((out/'.benchmark-output.json').read_text())
 if ledger['total_limit']!=plan['ceiling_bytes']:raise ValueError('Wait for retained ceiling')
 budget=Budget(out,'ir-cm-physmat-input',limits={'summary':1000000,'diagnostic':25000000,'total':plan['ceiling_bytes']},reason=plan['purpose']);archive=a.game/'aces.vromfs.bin';index=json.loads(gzip.decompress((out/'installed-index.json.gz').read_bytes()));name='config/physmat.blk'
 if sha(archive)!=index['sha256'] or sum(r['path']==name for r in index['entries'])!=1:raise ValueError('Exact installed resource identity')
 tool=out/'tools/wt_ext_cli.exe';stage=out/'ir-cm-inputs-stage';stage.mkdir(exist_ok=True);expected=stage/(archive.name+'_u')/'config/physmat.blkx';retained=out/'ir-cm-inputs-physmat.json.gz';report_path=out/'ir-cm-inputs-physmat-summary.json'
 if expected.exists():raise ValueError('Existing staging file is not owned by this run')
 command=[str(tool),'unpack_vromf','-i',str(archive),'-o',str(stage),'--folder',name,'--format','Json','--blk_extension','blkx']
 report={'status':'active','owner':'IR integration / current CM auxiliary inputs','asset':name,'archive':str(archive),'archive_sha256':index['sha256'],'resource_version':index['version'],'command':command,'extractor_sha256':sha(tool),'source_sha256':sha(Path(__file__)),
  'native_provenance':'UnitManager initializer140370470 selects config/physmat.blk at140370604..611. Auxiliary140bae480 uses0x188-byte records atworld+678+40 andcount+50.',
  'exception':{'purpose':'Exact-file external decoder staging for one required current physmat input','owner':'IR integration agent','staging_ceiling_bytes':1000000,'retained_ceiling_bytes':1000000,'retained_evidence':'One compressed decoded resource and hashes','cleanup_condition':'Remove only exact owned staging file after bounded retention or recorded failure'}}
 budget.json(report_path,report)
 try:
  if budget.usage()+2000000>=plan['ceiling_bytes']:raise ValueError('Insufficient shared reserve')
  proc=subprocess.Popen(command,stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL);deadline=time.monotonic()+60
  while proc.poll() is None:
   if expected.exists() and expected.stat().st_size>1000000 or time.monotonic()>deadline:proc.kill();proc.wait();raise ValueError('Exact physmat stage/time cap')
   time.sleep(.02)
  if proc.returncode or not expected.exists() or expected.stat().st_size>1000000:raise ValueError('Exact physmat extraction failed or exceeded cap')
  raw=expected.read_bytes();json.loads(raw);packed=gzip.compress(raw,mtime=0)
  if len(packed)>1000000 or not budget.write(retained,lambda f:f.write(packed),kind='diagnostic'):raise ValueError('Physmat retention incomplete')
  report.update(status='complete',raw_bytes=len(raw),gzip_bytes=len(packed),sha256=hashlib.sha256(raw).hexdigest(),gzip_sha256=sha(retained),retained_path=str(retained.relative_to(out)))
 except Exception as exc:report.update(status='incomplete',cause=type(exc).__name__+': '+str(exc))
 finally:
  if expected.exists() and expected.resolve().is_relative_to(stage.resolve()):expected.unlink()
 budget.json(report_path,report);print(json.dumps({k:report.get(k) for k in ('status','raw_bytes','gzip_bytes','cause')}));return max(budget.finish(),report['status']!='complete')
if __name__=='__main__':raise SystemExit(main())
