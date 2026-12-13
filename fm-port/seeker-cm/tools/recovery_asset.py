"""Retain one explicitly named current asset for mechanics recovery only."""
import argparse,gzip,hashlib,json,subprocess,time
from pathlib import Path,PurePosixPath
from common import ROOT,references,sha

def main():
 ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('references',type=Path);ap.add_argument('asset');a=ap.parse_args()
 key=PurePosixPath(a.asset)
 if key.is_absolute() or '..' in key.parts or key.suffix!='.blk':raise ValueError('Exact relative blk path required')
 out=ROOT/'outputs/seeker-cm';_,Budget=references(a.references);b=Budget(out,'recovery-asset');authority=json.loads((out/'installed-assets.json').read_text());archive=Path(authority['archive']);tool=out/'tools/wt_ext_cli.exe'
 if sha(archive)!=authority['archive_sha256'] or sha(tool)!=authority['tool_sha256']:raise ValueError('Input identity changed')
 index=json.loads(gzip.decompress((out/'installed-index.json.gz').read_bytes()))
 if a.asset not in {r['path'] for r in index['entries']}:raise ValueError('Not in current archive index')
 stage=out/'recovery-asset-stage';expected=stage/(archive.name+'_u')/str(key.with_suffix('.blkx'));target=out/'recovery-assets'/str(key.with_suffix('.json.gz'));report_path=out/'recovery-assets.json'
 report=json.loads(report_path.read_text()) if report_path.exists() else {'owner':'seeker-cm','assets':{},'failures':{}}
 if a.asset in report['assets']:raise ValueError('Already retained; inspect before replacement')
 if expected.exists():raise ValueError('Unexpected staging file')
 cap=4000000
 report['writer']={'maximum_staging_bytes':cap,'maximum_seconds':60,'scope':'One exact file. This case is its own representative pilot; no broad batch.','cleanup':'Remove exact owned staging file after compressed identity verification.'}
 b.json(report_path,report)
 if b.usage()+cap*2>150000000:raise ValueError('Insufficient declared staging reserve')
 stage.mkdir(exist_ok=True)
 command=[str(tool),'unpack_vromf','-i',str(archive),'-o',str(stage),'--folder',a.asset,'--format','Json','--blk_extension','blkx']
 process=subprocess.Popen(command,stdout=subprocess.DEVNULL,stderr=subprocess.PIPE);thread,log=b.drain(process.stderr,out/'recovery-asset.log');deadline=time.monotonic()+60
 try:
  while process.poll() is None:
   if time.monotonic()>deadline or (expected.exists() and expected.stat().st_size>cap):process.kill();process.wait();raise ValueError('Exact-file extraction cap')
   time.sleep(.02)
  thread.join()
  if process.returncode or not expected.is_file() or expected.stat().st_size>cap:raise ValueError('Exact-file extraction failed or exceeded cap')
  raw=expected.read_bytes();json.loads(raw);digest=hashlib.sha256(raw).hexdigest()
  assert b.write(target,lambda f:f.write(gzip.compress(raw,mtime=0)),kind='diagnostic')
  if hashlib.sha256(gzip.decompress(target.read_bytes())).hexdigest()!=digest:raise ValueError('Retained identity')
  report['assets'][a.asset]={'path':target.relative_to(out).as_posix(),'bytes':len(raw),'gzip_bytes':target.stat().st_size,'sha256':digest,'archive':str(archive),'archive_sha256':sha(archive),'tool_sha256':sha(tool),'command':command,'source_sha256':sha(Path(__file__))}
  if not expected.resolve().is_relative_to(stage.resolve()):raise ValueError('Staging ownership')
  expected.unlink()
 except Exception as exc:report['failures'][a.asset]=str(exc)[:1000];raise
 finally:report['last_log']=log;b.json(report_path,report)
 print(json.dumps(report['assets'][a.asset]));return b.finish()
if __name__=='__main__':raise SystemExit(main())
