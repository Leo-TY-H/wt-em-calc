"""Retain current mounted-countermeasure absence evidence; final batch only."""
import gzip,hashlib,json,sys
from pathlib import Path
from common import ROOT,current_pe,references,sha,BUILD,BINARY_SHA256
def main():
 ref,binary=map(Path,sys.argv[1:3]);out=ROOT/'outputs/seeker-cm';_,Budget=references(ref);plan=json.loads((out/'connected-mechanisms-plan.json').read_text());ledger=json.loads((out/'.benchmark-output.json').read_text())
 if ledger['total_limit']!=plan['ceiling_bytes']:raise ValueError('Wait for retained ceiling')
 budget=Budget(out,'radar-mounted-countermeasure-census',limits={'summary':1000000,'diagnostic':25000000,'total':plan['ceiling_bytes']},reason=plan['purpose']);pe=current_pe(ref,binary);fleet_path=out/'ir-world-aircraft-inputs.json.gz';fleet=json.loads(gzip.decompress(fleet_path.read_bytes()));rows=[]
 for unit in fleet['units']:
  path=out/'installed/gamedata/flightmodels'/(unit['id']+'.json.gz')
  if sha(path)!=unit['aircraft_asset_sha256']:raise ValueError('Vehicle source identity changed')
  doc=json.loads(gzip.decompress(path.read_bytes()));matches=[]
  def walk(value,prefix=''):
   if isinstance(value,dict):
    for key,child in value.items():
     if key=='counterMeasure':matches.append(prefix+'/'+key)
     walk(child,prefix+'/'+key)
   elif isinstance(value,list):
    for j,child in enumerate(value):walk(child,prefix+'/'+str(j))
  walk(doc);rows.append({'id':unit['id'],'source':str(path.relative_to(ROOT)),'source_sha256':unit['aircraft_asset_sha256'],'mounted_count':0 if not matches else None,'matching_paths':matches,'status':'native_absent_child' if not matches else 'resource_dispatch_required'})
 starts=(0x1430f7bf0,0x144060560,0x144060710,0x14372d860,0x14372db80);hashes={hex(a):hashlib.sha256(pe.read(a,pe.function(a)[1]-a)).hexdigest() for a in starts}
 report={'status':'complete_empty' if rows and all(r['mounted_count']==0 for r in rows) else 'requires_mounted_resources','binary_build':BUILD,'binary_sha256':BINARY_SHA256,'fleet':len(rows),'rows':rows,'fleet_manifest_sha256':sha(fleet_path),'original_code_sha256':hashes,'key':'counterMeasure','case_sensitive':True,'provenance':{'loader':'1430f7bf0..1430f8258; key147832462, blk1477f2a04, type147837c8c','aircraft_call':'140dc6e47..6b passes unit+1400 and effective vehicle DataBlock from140dc6c5f..70','common_unit_call':'1404747a5..c6 passes unit+1400','append':'1430f80be..80c9; native count at container+10 = unit+1410','radar_type':'ecm1477dab8b registered140c682ed..2fb; factory144060560','infrared_type':'ircm1477dab04 registered140c6832c..33a; factory14372d860','registry_transition':'144060710 family1,14372db80 family4; call1405f8000 on enable and1405f83b0 on disable'},'scope':'No exact counterMeasure child anywhere in the current effective vehicle document, hence loader cannot resolve/create a mounted resource. Lowercase countermeasure program blocks are distinct. Any future matching child invalidates empty-registry binding until its actual blk/type dispatch is resolved.','tool_sha256':sha(Path(__file__))}
 budget.json(out/'radar-mounted-countermeasures.json',report);print(json.dumps({'status':report['status'],'fleet':len(rows),'nonempty':[r['id'] for r in rows if r['mounted_count']!=0]}));return max(budget.finish(),report['status']!='complete_empty')
if __name__=='__main__':raise SystemExit(main())
