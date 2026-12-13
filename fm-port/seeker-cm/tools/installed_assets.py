"""Read installed game assets into a bounded, owned compressed evidence set.

The public datamine supplies the catalogue seed. Installed VROMFS supplies the
actual authored values. Extraction is restricted to one exact file per process.
"""
import argparse,gzip,hashlib,json,os,subprocess,sys,time
from pathlib import Path,PurePosixPath
from common import ROOT,references,sha

def main():
 ap=argparse.ArgumentParser(description=__doc__)
 for key in ('references','live','game'):ap.add_argument('--'+key,type=Path,required=True)
 ap.add_argument('--extra',nargs='*',default=[],help='Additional exact .blk paths from the installed index')
 a=ap.parse_args();_,Budget=references(a.references);out=ROOT/'outputs/seeker-cm'
 budget=Budget(out,'installed-assets');exe=out/'tools/wt_ext_cli.exe';stage=out/'asset-stage'
 stage.mkdir(exist_ok=True)
 archive=a.game/'aces.vromfs.bin'
 archive_overrides={'config/flightmodels.blk':a.game/'char.vromfs.bin','config/modifications.blk':a.game/'char.vromfs.bin'}
 version=json.loads(subprocess.check_output([str(exe),'vromf_version','-i',str(archive)],text=True))[0]['aces.vromfs.bin']
 report={'owner':'seeker-cm workstream','archive':str(archive),'archive_sha256':sha(archive),'resource_version':version,
  'tool_sha256':sha(exe),'status':'active','assets':{},'failures':{},
  'pilot':{'missile_json_bytes':23698,'aircraft_json_bytes':196137},
  'external_writer_exception':{'purpose':'Exact-file extraction by reviewed third-party parser; immediately compress through OutputBudget',
   'owner':'seeker-cm workstream','staging_ceiling_bytes':16000000,'poll_seconds':.02,
   'cleanup':'Remove only the expected owned staging file after bounded retention; failures remain recorded'},
  'scope':'Every supplied live aircraft and launch profile plus observed flare/chaff definitions; asset presence alone is not mechanics verification'}
 if (out/'installed-assets.json').exists():
  previous=json.loads((out/'installed-assets.json').read_text())
  if previous['archive_sha256']!=report['archive_sha256']:raise ValueError('Installed archive changed; preserve the previous evidence before refreshing')
  report['assets']=previous['assets'];report['failures']=previous['failures']
  if 'gamedata/flightmodels/config.blk' in report['failures']:
   report['resolved_path_error']={'requested':'gamedata/flightmodels/config.blk','correct':'char.vromfs.bin/config/flightmodels.blk','source':'scripts/sync_game_data.py FIXED_FILES'}
   del report['failures']['gamedata/flightmodels/config.blk']
 report['additional_archives']={str(p):sha(p) for p in set(archive_overrides.values())}
 budget.json(out/'installed-assets.json',report)
 units=json.loads((a.live/'app/live/fm/units.json').read_text())['units']
 profiles=json.loads((a.live/'scripts/missile_model/launch-profiles/index.json').read_text())['profiles']
 queue=['config/gameparams.blk','config/gameplay.blk','config/flightmodels.blk','config/modifications.blk','config/controls.blk']
 queue+=a.extra
 queue += ['gamedata/flightmodels/'+u['id']+'.blk' for u in units]
 queue += ['gamedata/weapons/rocketguns/'+Path(p['asset']).stem+'.blk' for p in profiles]
 queue += ['gamedata/weapons/rocketguns/'+p.stem+'.blk' for p in (a.references/'references/missile-sources').glob('*.blkx') if any(s in p.stem for s in ('flare','chaff','countermeasure'))]
 if (out/'installed-index.json.gz').exists():
  index_doc=json.loads(gzip.decompress((out/'installed-index.json.gz').read_bytes()))
  if index_doc['sha256']!=report['archive_sha256']:raise ValueError('Installed filename index is for another archive')
  queue += [r['path'] for r in index_doc['entries'] if r['path'].lower().startswith('gamedata/weapons/rocketguns/') and r['path'].endswith('.blk')]
  report['scope']='All rocketgun definitions in the installed archive, plus every supplied live aircraft/FM and relevant global/modification/control settings'
  report['rocketgun_index_count']=sum(r['path'].lower().startswith('gamedata/weapons/rocketguns/') and r['path'].endswith('.blk') for r in index_doc['entries'])
 seen=set();index=0
 while index<len(queue):
  name=queue[index].replace('\\','/').lower();index+=1
  if name in seen:continue
  seen.add(name);pp=PurePosixPath(name)
  if pp.is_absolute() or '..' in pp.parts or not name.endswith('.blk'):raise ValueError('Invalid asset path')
  selected_archive=archive_overrides.get(name,archive)
  expected=stage/(selected_archive.name+'_u')/str(pp.with_suffix('.blkx'))
  if expected.exists():raise ValueError('Unowned/stale staging output: '+str(expected))
  retained=out/'installed'/str(pp.with_suffix('.json.gz'))
  if name in report['assets'] and report['assets'][name]['retained']:
   raw=gzip.decompress(retained.read_bytes())
   if hashlib.sha256(raw).hexdigest()!=report['assets'][name]['sha256']:raise ValueError('Retained asset changed')
   doc=json.loads(raw)
   if isinstance(doc,dict) and isinstance(doc.get('fmFile'),str):queue.append('gamedata/flightmodels/'+doc['fmFile'])
   def append_refs(x):
    if isinstance(x,dict):
     for v in x.values():append_refs(v)
    elif isinstance(x,list):
     for v in x:append_refs(v)
    elif isinstance(x,str) and x.lower().startswith('gamedata/') and x.lower().endswith('.blk') and any(s in x.lower() for s in ('flare','chaff','countermeasure')):queue.append(x)
   append_refs(doc)
   continue
  try:
   if budget.usage()+16000000+2000000>=100000000:raise ValueError('Insufficient staging reserve within workstream budget')
   command=[str(exe),'unpack_vromf','-i',str(selected_archive),'-o',str(stage),'--folder',name,'--format','Json','--blk_extension','blkx']
   # No log file or broad archive extraction. stderr is bounded by the exact-file command.
   process=subprocess.Popen(command,stdout=subprocess.DEVNULL,stderr=subprocess.PIPE)
   deadline=time.monotonic()+60
   while process.poll() is None:
    if (expected.exists() and expected.stat().st_size>16000000) or time.monotonic()>deadline:
     process.kill();process.wait();raise ValueError('Exact-file extraction exceeded staging/time ceiling')
    time.sleep(.02)
   error=process.stderr.read(2000).decode(errors='replace')
   if process.returncode:raise ValueError(error)
   if not expected.exists():raise FileNotFoundError('Requested exact path not present in installed archive')
   if expected.stat().st_size>16000000:raise ValueError('Staging ceiling exceeded')
   raw=expected.read_bytes();doc=json.loads(raw)
   def write(f):
    with gzip.GzipFile(fileobj=f,mode='wb',mtime=0) as gz:gz.write(raw)
   saved=budget.write(retained,write,kind='diagnostic')
   report['assets'][name]={'path':str(retained.relative_to(out)),'archive':selected_archive.name,'sha256':hashlib.sha256(raw).hexdigest(),
    'raw_bytes':len(raw),'retained':saved,'gzip_bytes':retained.stat().st_size if saved else None}
   if isinstance(doc,dict) and isinstance(doc.get('fmFile'),str):
    queue.append('gamedata/flightmodels/'+doc['fmFile'])
   # Follow explicitly named CM/preset references only. No guessed weapon definitions.
   def walk(x):
    if isinstance(x,dict):
     for v in x.values():walk(v)
    elif isinstance(x,list):
     for v in x:walk(v)
    elif isinstance(x,str) and x.lower().startswith('gamedata/') and x.lower().endswith('.blk') and any(s in x.lower() for s in ('flare','chaff','countermeasure')):queue.append(x)
   walk(doc)
  except Exception as e:report['failures'][name]=str(e)[:500]
  finally:
   if expected.exists() and expected.resolve().is_relative_to(stage.resolve()):expected.unlink()
  if len(seen)%25==0:
   report['processed']=len(seen);budget.json(out/'installed-assets.json',report)
   print(json.dumps({'processed':len(seen),'queued':len(queue),'missing':len(report['failures'])}),flush=True)
 report['processed']=len(seen);report['status']='complete' if not report['failures'] and not budget.status()['evidence_incomplete'] else 'incomplete'
 report['remaining_staging_files']=[str(p.relative_to(out)) for p in stage.rglob('*') if p.is_file()]
 budget.json(out/'installed-assets.json',report)
 print(json.dumps({'status':report['status'],'processed':len(seen),'failures':report['failures'],'budget':budget.status()}))
 return budget.finish()
if __name__=='__main__':raise SystemExit(main())
