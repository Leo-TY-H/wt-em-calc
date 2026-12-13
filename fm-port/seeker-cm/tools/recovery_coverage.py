"""Regenerate fleet coverage from the recovery checklist, without live queries.

Recovery classifications never confer implementation or numerical acceptance.
All rows reference the original current asset; selected loadouts remain inputs.
"""
import csv,gzip,io,json,re,sys
from pathlib import Path
from common import ROOT,references,sha,BUILD,BINARY_SHA256

def checklist(path):
 rows=[]
 for line in path.read_text().splitlines():
  cells=[v.strip() for v in line.split('|')[1:-1]]
  if cells and re.fullmatch(r'(SIG|IR|RAD|CM|LCH|WARN|LIVE|SCOPE)-\d+',cells[0]):
   if len(cells)!=4 or cells[2] not in ('RECOVERED','PARTIAL','BLOCKED','NOT APPLICABLE'):raise ValueError('Unclassified mechanism: '+line)
   rows.append(dict(zip(('id','mechanism','status','evidence'),cells)))
 if len({r['id'] for r in rows})!=len(rows) or not rows:raise ValueError('Invalid mechanism identities')
 return rows

def main():
 ref=Path(sys.argv[1]);stopped='--stopped-by-user' in sys.argv[2:];out=ROOT/'outputs/seeker-cm';_,Budget=references(ref);b=Budget(out,'recovery-coverage');spec=ROOT/'fm-port/seeker-cm/specs/MECHANICS-RECOVERY.md';mechanisms=checklist(spec)
 inputs=['installed-assets.json','fm-input-audit.json','aircraft-properties.json','live-missile-catalogue.json','cm-properties.json','cm-catalogue.json.gz','ir-flight-properties.json','radar-flight-properties.json','ir-world-aircraft-inputs.json.gz']
 def read(name):
  p=out/name;raw=p.read_bytes();return json.loads(gzip.decompress(raw) if name.endswith('.gz') else raw)
 assets=read('installed-assets.json');fleet=read('fm-input-audit.json')['units'];coeff={r['id']:r for r in read('aircraft-properties.json')['aircraft']};missiles=read('live-missile-catalogue.json')['missiles'];cm=read('cm-properties.json')['profiles'];mounts={r['id']:r for r in read('cm-catalogue.json.gz')['aircraft']}
 if (len(fleet),len(missiles),len(cm))!=(96,123,24):raise ValueError('Supported catalogue changed; review scope explicitly')
 def state(prefixes):
  selected=[r for r in mechanisms if any(r['id'].startswith(p+'-') for p in prefixes)]
  states={r['status'] for r in selected}
  return ('BLOCKED' if 'BLOCKED' in states else 'PARTIAL' if 'PARTIAL' in states else 'RECOVERED' if 'RECOVERED' in states else 'NOT APPLICABLE'),','.join(r['id'] for r in selected if r['status'] in ('PARTIAL','BLOCKED'))
 signature,sig_gaps=state(['SIG']);countermeasures,cm_gaps=state(['CM']);warnings,warning_gaps=state(['WARN']);order,order_gaps=state(['LIVE']);rows=[]
 def append(kind,identity,asset,family,sig,seek,cm_state,gaps,detail):
  entry=assets['assets'].get(asset)
  if not entry:raise ValueError('Unresolved source identity '+asset)
  rows.append({'kind':kind,'id':identity,'family':family,'signature_recovery':sig,'seeker_recovery':seek,'countermeasure_recovery':cm_state,'warning_recovery':warnings if kind=='aircraft' else 'NOT APPLICABLE','phase_recovery':order,'unresolved_mechanisms':','.join(filter(None,[gaps,order_gaps,warning_gaps if kind=='aircraft' else ''])),'implementation':'DRAFT; incomplete','validation':'Historical components only; current connected code unvalidated','live_integration':'NOT STARTED in this milestone','source':asset,'source_sha256':entry['sha256'],'scope_detail':detail})
 for unit in fleet:
  identity=unit['id']
  if identity not in coeff or identity not in mounts:raise ValueError('Missing aircraft input '+identity)
  m=mounts[identity];common=sum(bool(x.get('common_assignment_match')) for x in m['mounts'])
  append('aircraft',identity,'gamedata/flightmodels/'+identity+'.blk','jet',signature,'NOT APPLICABLE',countermeasures,','.join(filter(None,[sig_gaps,cm_gaps])),f"{len(m['mounts'])} authored alternative CM mounts; {common} common-assignment matches; not simultaneous inventory")
 for missile in missiles:
  family=missile['family'];prefix='IR' if family=='optical' else 'RAD' if family=='radar' else None
  if prefix is None:raise ValueError('New live seeker family')
  seeker,gaps=state([prefix,'LCH'])
  append('missile',missile['id'],'gamedata/weapons/rocketguns/'+missile['id']+'.blk',family,signature,seeker,countermeasures,','.join(filter(None,[sig_gaps,gaps,cm_gaps])),'Current live catalogue ID; countermeasure status includes decoy competition dependencies')
 for i,profile in enumerate(cm):
  identity=profile['asset']+'#'+'/'.join(map(str,profile['path']))
  append('countermeasure_option',identity,profile['asset'],'flare/chaff',countermeasures,'NOT APPLICABLE',countermeasures,cm_gaps,'Distinct authored projectile option, not just launcher basename')
 if len({(r['kind'],r['id']) for r in rows})!=len(rows):raise ValueError('Duplicate coverage row')
 buf=io.StringIO(newline='');w=csv.DictWriter(buf,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows);data=buf.getvalue().encode()
 counts={s:sum(r['status']==s for r in mechanisms) for s in ('RECOVERED','PARTIAL','BLOCKED','NOT APPLICABLE')}
 report={'milestone':'mechanics recovery','status':'IN PROGRESS' if counts['PARTIAL'] else 'INCOMPLETE' if counts['BLOCKED'] else 'COMPLETE','stop_condition_satisfied':not counts['PARTIAL'],'mechanism_counts':counts,'mechanisms':mechanisms,'aircraft':len(fleet),'missiles':len(missiles),'countermeasure_options':len(cm),'rows':len(rows),'binary_build':BUILD,'binary_sha256':BINARY_SHA256,'resource_version':assets['resource_version'],'source_hashes':{str(p.relative_to(ROOT)):sha(p) for p in [spec,Path(__file__),*[out/n for n in inputs]]},'scope':'Current catalogue only. Recovery is not implementation, validation or integration. Historical coverage-current files remain a separate checkpoint.','csv_bytes':len(data)}
 if stopped:
  report['stopped_by_user']=True
  report['stop_instruction']='collect findings and stop'
  if counts['PARTIAL'] or counts['BLOCKED']:report['status']='STOPPED; INCOMPLETE'
 encoded=(json.dumps(report,separators=(',',':'))+'\n').encode()
 if len(data)+len(encoded)>1000000:raise ValueError('Shared summary budget')
 assert b.write(out/'coverage-recovery.csv',lambda f:f.write(data),kind='summary')
 assert b.write(out/'coverage-recovery.json',lambda f:f.write(encoded),kind='summary')
 print(json.dumps({k:report[k] for k in ('status','stop_condition_satisfied','mechanism_counts','rows','csv_bytes')}));return b.finish()
if __name__=='__main__':raise SystemExit(main())
