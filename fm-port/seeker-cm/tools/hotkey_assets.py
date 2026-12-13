"""Bounded exact-file extraction of current keyboard/mouse-aim control data."""
import argparse,gzip,hashlib,json,subprocess,time
from pathlib import Path,PurePosixPath
from common import ROOT,references,sha
FILES=('hotkey.base.keyboard_ma.blk','hotkey.base.keyboard.blk','hotkey.keyboard.blk',
       'hotkey.default.blk','hotkey.keyboard_updates.blk','hotkey.keyboard_ver0.blk',
       'hotkey.keyboard_ver1.blk','hotkey.keyboard_ver2.blk','list.blk')
def main():
 ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('references',type=Path);ap.add_argument('--pilot',action='store_true');a=ap.parse_args()
 out=ROOT/'outputs/seeker-cm';_,Budget=references(a.references);budget=Budget(out,'current-hotkey-assets')
 authority=json.loads((out/'installed-assets.json').read_text());archive=Path(authority['archive']);tool=out/'tools/wt_ext_cli.exe'
 if sha(archive)!=authority['archive_sha256'] or sha(tool)!=authority['tool_sha256']:raise ValueError('Installed archive/parser identity changed')
 stage=out/'hotkey-stage';stage.mkdir(exist_ok=True);manifest=out/'hotkey-assets.json'
 report=json.loads(manifest.read_text()) if manifest.exists() else {'owner':'seeker-cm','archive_sha256':authority['archive_sha256'],'tool_sha256':authority['tool_sha256'],'assets':{},'failures':{},'status':'active'}
 if report['archive_sha256']!=authority['archive_sha256']:raise ValueError('Preserve old hotkey evidence before archive refresh')
 report['bounded_stage']={'maximum_one_file_bytes':2000000,'maximum_seconds':60,'cleanup':'Only exact expected staging files after retained gzip identity check','purpose':'Resolve current game keyboard presets, action identifiers and authored mappings'}
 budget.json(manifest,report)
 selected=(FILES[2],) if a.pilot else FILES
 for name in selected:
  key='config/hotkeys/'+name
  if key in report['assets']:continue
  relative=PurePosixPath(key).with_suffix('.blkx');expected=stage/(archive.name+'_u')/str(relative)
  if expected.exists():raise ValueError('Existing staging file has not been assigned to this invocation')
  command=[str(tool),'unpack_vromf','-i',str(archive),'-o',str(stage),'--folder',key,'--format','Json','--blk_extension','blkx']
  if budget.usage()+4000000>json.loads((out/'connected-mechanisms-plan.json').read_text())['ceiling_bytes']:raise ValueError('Insufficient bounded staging reserve')
  process=subprocess.Popen(command,stdout=subprocess.DEVNULL,stderr=subprocess.PIPE);thread,log=budget.drain(process.stderr,out/'hotkey-extract.log');deadline=time.monotonic()+60
  try:
   while process.poll() is None:
    if time.monotonic()>deadline or (expected.exists() and expected.stat().st_size>2000000):
     process.kill();process.wait();raise ValueError('Owned exact-file extractor exceeded declared ceiling')
    time.sleep(.02)
   thread.join()
   if process.returncode or not expected.is_file():raise ValueError('Extraction failed, returncode='+str(process.returncode))
   if expected.stat().st_size>2000000:raise ValueError('Staging output ceiling')
   raw=expected.read_bytes();json.loads(raw);target=out/'hotkeys'/(name+'.json.gz')
   def write(f):
    with gzip.GzipFile(fileobj=f,mode='wb',mtime=0) as z:z.write(raw)
   if not budget.write(target,write,kind='diagnostic'):raise ValueError('Required key data not retained')
   h=hashlib.sha256(raw).hexdigest()
   if hashlib.sha256(gzip.decompress(target.read_bytes())).hexdigest()!=h:raise ValueError('Retained extraction differs')
   report['assets'][key]={'path':str(target.relative_to(out)),'bytes':len(raw),'gzip_bytes':target.stat().st_size,'sha256':h,'command':command}
   pilot={'case':key,'raw_bytes':len(raw),'projected_raw_bytes':len(raw)*len(FILES)}
   report.setdefault('pilots',[]).append(pilot)
   if len(raw)>report.get('pilot',{}).get('raw_bytes',0):report['pilot']=pilot
   if report['pilot']['projected_raw_bytes']>18000000:raise ValueError('Pilot exceeds declared batch envelope')
   if expected.resolve().is_relative_to(stage.resolve()):expected.unlink()
  except Exception as e:report['failures'][key]=str(e)[:1000];raise
  finally:report['last_log']=log;budget.json(manifest,report)
 report['status']='pilot_complete' if a.pilot else 'complete';report['remaining_stage']=[str(p.relative_to(out)) for p in stage.rglob('*') if p.is_file()]
 budget.json(manifest,report);print(json.dumps({'status':report['status'],'files':len(report['assets']),'retained_bytes':sum(v['gzip_bytes'] for v in report['assets'].values()),'pilot':report.get('pilot')}));return budget.finish()
if __name__=='__main__':raise SystemExit(main())
