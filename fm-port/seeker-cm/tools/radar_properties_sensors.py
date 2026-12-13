"""Bounded exact current sensor resources referenced by the96 aircraft documents."""
import argparse,gzip,hashlib,json,subprocess,time
from pathlib import Path,PurePosixPath
from common import ROOT,references,sha

def main():
 ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--references',type=Path,required=True);ap.add_argument('--game',type=Path,required=True);ap.add_argument('--pilot',action='store_true');args=ap.parse_args();out=ROOT/'outputs/seeker-cm';_,Budget=references(args.references);plan=json.loads((out/'connected-mechanisms-plan.json').read_text());ledger=json.loads((out/'.benchmark-output.json').read_text())
 if ledger['total_limit']!=plan['ceiling_bytes']:raise ValueError('Wait for retained ceiling')
 budget=Budget(out,'radar-sensor-resource-pilot' if args.pilot else 'radar-sensor-resources',limits={'summary':1000000,'diagnostic':25000000,'total':plan['ceiling_bytes']},reason=plan['purpose']);archive=args.game/'aces.vromfs.bin';installed=json.loads((out/'installed-assets.json').read_text());archive_hash=sha(archive)
 if archive_hash!=installed['archive_sha256']:raise ValueError('Installed archive identity changed')
 fleet_path=out/'ir-world-aircraft-inputs.json.gz';fleet=json.loads(gzip.decompress(fleet_path.read_bytes()));names={};index=json.loads(gzip.decompress((out/'installed-index.json.gz').read_bytes()));indexed={row['path'].lower():row for row in index['entries']}
 if index['sha256']!=archive_hash:raise ValueError('Filename index identity')
 for unit in fleet['units']:
  path=out/'installed/gamedata/flightmodels'/(unit['id']+'.json.gz')
  if sha(path)!=unit['aircraft_asset_sha256']:raise ValueError('Vehicle source identity')
  config=json.loads(gzip.decompress(path.read_bytes()));rows=config.get('sensors',{}).get('sensor',[]);rows=rows if isinstance(rows,list) else [rows]
  for ordinal,row in enumerate(rows):
   name=row.get('blk')
   if name is None:continue
   name=name.replace('\\','/').lower();pp=PurePosixPath(name)
   if pp.is_absolute() or '..' in pp.parts or not name.startswith('gamedata/sensors/') or not name.endswith('.blk') or name not in indexed:raise ValueError('Unindexed exact sensor path '+name)
   names.setdefault(name,[]).append({'unit':unit['id'],'ordinal':ordinal,'source_sha256':unit['aircraft_asset_sha256']})
 selected=sorted(names)
 if args.pilot:selected=['gamedata/sensors/us_an_apg_73_hms.blk']
 prefix='radar-sensor-resources-pilot' if args.pilot else 'radar-sensor-resources';report_path=out/(prefix+'.json');history=[]
 if report_path.exists():
  old=json.loads(report_path.read_text());history=old.get('failure_history',[])+old.get('failures',[])
 tool=out/'tools/wt_ext_cli.exe';stage=out/'radar-sensor-stage';stage.mkdir(exist_ok=True);rows=[];failures=[];retained_bytes=0
 report={'status':'active','resource_version':installed['resource_version'],'archive':str(archive),'archive_sha256':archive_hash,'extractor_sha256':sha(tool),'fleet_sha256':sha(fleet_path),'referenced_count':len(names),'selected_count':len(selected),'pilot':args.pilot,'resources':rows,'failures':failures,'failure_history':history,'exception':{'purpose':'Recover exact current sensor resource types and emitter definitions for native aircraft auxiliary[0] dispatch','owner':'radar integration agent','stage_ceiling_bytes':4000000,'retained_ceiling_bytes':5000000,'retention':'One compressed copy per explicitly referenced sensor; per-resource source identity and type','cleanup':'Remove only exact owned staging file after bounded retention; preserve failure summaries'},'native_loader':'1430f89b0: sensor14777f1d4→blk1477f2a04→type147837c8c; constructor dispatch1430f8e5f, instance1430f8ed4','tool_sha256':sha(Path(__file__))}
 budget.json(report_path,report)
 #A single staging file is polled under a4MB ceiling; compression is bounded by
 #OutputBudget as written, with an independent5MB retained resource ceiling.
 for name in selected:
  source_name=indexed[name]['path'];expected=stage/(archive.name+'_u')/str(PurePosixPath(source_name).with_suffix('.blkx'));retained=out/'radar-sensors'/str(PurePosixPath(name).relative_to('gamedata/sensors').with_suffix('.json.gz'))
  if expected.exists():raise ValueError('Existing staging file has unknown ownership: '+str(expected))
  try:
   if retained.exists():raw=gzip.decompress(retained.read_bytes())
   else:
    if budget.usage()+5000000>=plan['ceiling_bytes']:raise ValueError('Insufficient shared reserve')
    command=[str(tool),'unpack_vromf','-i',str(archive),'-o',str(stage),'--folder',source_name,'--format','Json','--blk_extension','blkx'];proc=subprocess.Popen(command,stdout=subprocess.DEVNULL,stderr=subprocess.PIPE);deadline=time.monotonic()+60
    while proc.poll() is None:
     if expected.exists() and expected.stat().st_size>4000000 or time.monotonic()>deadline:proc.kill();proc.wait();raise ValueError('Exact sensor extraction exceeded stage/time ceiling')
     time.sleep(.02)
    error=proc.stderr.read(2000).decode(errors='replace')
    if proc.returncode:raise ValueError(error)
    if not expected.exists() or expected.stat().st_size>4000000:raise ValueError('Missing/oversized exact sensor output')
    raw=expected.read_bytes();json.loads(raw);compressed=gzip.compress(raw,mtime=0)
    if retained_bytes+len(compressed)>5000000:raise ValueError('Sensor retained5MB cap')
    if not budget.write(retained,lambda f:f.write(compressed),kind='diagnostic'):raise ValueError('Sensor evidence not retained')
   doc=json.loads(raw);retained_bytes+=retained.stat().st_size
   if retained_bytes>5000000:raise ValueError('Retained sensor cap')
   rows.append({'asset':name,'path':str(retained.relative_to(out)),'sha256':hashlib.sha256(raw).hexdigest(),'gzip_sha256':sha(retained),'raw_bytes':len(raw),'gzip_bytes':retained.stat().st_size,'type':doc.get('type'),'references':names[name]})
  except Exception as exc:failures.append({'asset':name,'cause':type(exc).__name__+': '+str(exc)[:500]})
  finally:
   if expected.exists() and expected.resolve().is_relative_to(stage.resolve()):expected.unlink()
 if args.pilot:report['projected_retained_bytes']=retained_bytes*len(names)
 report['status']='complete' if len(rows)==len(selected) and not failures else 'incomplete';report['retained_bytes']=retained_bytes;budget.json(report_path,report);print(json.dumps({'status':report['status'],'loaded':len(rows),'selected':len(selected),'retained_bytes':retained_bytes,'projected_retained_bytes':report.get('projected_retained_bytes'),'failures':failures}));return max(budget.finish(),bool(failures))
if __name__=='__main__':raise SystemExit(main())
