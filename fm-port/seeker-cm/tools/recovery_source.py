"""Retain an explicit, bounded allowlist of plaintext installed game scripts."""
import argparse,gzip,hashlib,json
from pathlib import Path,PurePosixPath
from common import ROOT,references,sha
from installed_index import read_index

def main():
 ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('references',type=Path);ap.add_argument('archive',type=Path);ap.add_argument('paths',nargs='+');a=ap.parse_args()
 if not 1<=len(a.paths)<=16:raise ValueError('Explicit small source allowlist required')
 out=ROOT/'outputs/seeker-cm';_,Budget=references(a.references);b=Budget(out,'recovery-source');index,payload=read_index(a.archive,True);lookup={r['path']:r for r in index['entries']};selected=[]
 for name in a.paths:
  path=PurePosixPath(name)
  if path.is_absolute() or '..' in path.parts or path.suffix not in ('.nut','.das','.css','.tpl'):raise ValueError('Plain source path required')
  row=lookup[name]
  if row['stored_bytes']>200000:raise ValueError('Finite per-source ceiling')
  raw=bytes(payload[row['offset']:row['offset']+row['stored_bytes']]);raw.decode('utf-8');selected.append((name,row,raw))
 if sum(len(r[2]) for r in selected)>1000000:raise ValueError('Finite source batch ceiling')
 manifest=out/'recovery-source.json';report=json.loads(manifest.read_text()) if manifest.exists() else {'owner':'seeker-cm','assets':{}}
 report['budget']={'per_file_bytes':200000,'batch_raw_bytes':1000000,'purpose':'Exact current game source evidence, no runtime changes or UI development','pilot':{'path':selected[0][0],'bytes':len(selected[0][2]),'projected_batch_bytes':max(len(r[2]) for r in selected)*len(selected)}}
 assert b.json(manifest,report)
 for name,row,raw in selected:
  key=a.archive.name+':'+name;digest=hashlib.sha256(raw).hexdigest()
  if key in report['assets']:
   if report['assets'][key]['sha256']!=digest:raise ValueError('Retained source changed; preserve prior authority')
   continue
  target=out/'recovery-source'/a.archive.name/(name+'.gz')
  assert b.write(target,lambda f:f.write(gzip.compress(raw,mtime=0)),kind='diagnostic')
  if hashlib.sha256(gzip.decompress(target.read_bytes())).hexdigest()!=digest:raise ValueError('Retained source mismatch')
  report['assets'][key]={'path':target.relative_to(out).as_posix(),'archive':str(a.archive),'archive_sha256':index['sha256'],'resource_version':index['version'],'source_span':row,'bytes':len(raw),'gzip_bytes':target.stat().st_size,'sha256':digest,'extractor_sha256':sha(Path(__file__))}
 assert b.json(manifest,report);print(json.dumps({'sources':len(selected),'raw_bytes':sum(len(r[2]) for r in selected),'retained_files':len(report['assets'])}));return b.finish()
if __name__=='__main__':raise SystemExit(main())
