"""Read current live snapshot resource-row availability; never execute/modify FM."""
import argparse,gzip,hashlib,json,struct
from pathlib import Path
from common import ROOT,references,sha
from fm_inputs import inflate
from fm_snapshot import Snapshot,sections,overlay
def main():
 ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--references',type=Path,required=True);ap.add_argument('--live',type=Path,required=True);ap.add_argument('--pilot',action='store_true');a=ap.parse_args()
 out=ROOT/'outputs/seeker-cm';_,Budget=references(a.references);budget=Budget(out,'fm-resource-input-audit')
 root=a.live/'app/live/fm';manifest=json.loads((root/'manifest.json').read_text());fleet=json.loads((root/'units.json').read_text());meta=manifest['snapshot'];parts=[];inputs={}
 for row in meta['parts']:
  p=root/row['path'];packed=p.read_bytes()
  if len(packed)!=row['bytes'] or hashlib.sha256(packed).hexdigest()!=row['sha256']:raise ValueError('Base part identity')
  parts.append(packed);inputs[str(p)]=row['sha256']
 base=inflate(b''.join(parts),meta['raw_bytes']);parts.clear();base_hash=hashlib.sha256(base).hexdigest()
 if base_hash!=meta['raw_sha256'] or base_hash!=fleet['base_raw_sha256']:raise ValueError('Snapshot base identity')
 baseline=sections(base);records=[];pilot=None;selected=fleet['units'][:1] if a.pilot else fleet['units']
 for unit in selected:
  data=baseline;ov=unit.get('overlay');snapshot_hash=base_hash
  if ov:
   p=root/ov['path'];packed=p.read_bytes()
   if len(packed)!=ov['bytes'] or hashlib.sha256(packed).hexdigest()!=ov['sha256']:raise ValueError('Overlay compressed identity')
   raw=inflate(packed,ov['raw_bytes'])
   if hashlib.sha256(raw).hexdigest()!=ov['raw_sha256']:raise ValueError('Overlay identity')
   data,snapshot_hash=overlay(baseline,base_hash,raw)
   if snapshot_hash!=ov['target_sha256']:raise ValueError('Overlay target identity')
   inputs[str(p)]=ov['sha256']
  snapshot=Snapshot(data);row={'id':unit['id'],'snapshot_sha256':snapshot_hash}
  try:
   fm=snapshot.scalar(snapshot.unit+0x3030,'<Q');pointer=snapshot.scalar(fm+0x54b0,'<Q');count=snapshot.scalar(fm+0x54c0,'<I');capacity=snapshot.scalar(fm+0x54c4,'<I')
   if count>1024:raise ValueError('Unexpected resource count; inspect layout before retaining')
   payload=snapshot.read(pointer,count*36) if count else b''
   row.update(fm=hex(fm),resources=hex(pointer),count=count,capacity_word=capacity,
      rows_hex=payload.hex(),rows_sha256=hashlib.sha256(payload).hexdigest(),status='available')
  except Exception as e:row.update(status='open',cause=str(e)[:500])
  records.append(row)
  if pilot is None:
   size=len(json.dumps(row).encode());pilot={'id':unit['id'],'bytes':size,'projected_full_bytes':size*len(fleet['units'])}
   if pilot['projected_full_bytes']>800000:raise ValueError('Pilot exceeds summary reserve')
  del snapshot,data
 report={'status':'pilot_complete' if a.pilot else 'complete','scope':'Read-only snapshot input availability, not dynamic mass-update acceptance. Native1431a06f0 and supplied aggregate_mass_0d29ef3d identify the36-byte row layout; raw capacity word is retained without inferring allocator ownership. No snapshot copies retained.',
  'base_sha256':base_hash,'units':records,'available':sum(r['status']=='available' for r in records),'pilot':pilot,'inputs':inputs,'source_sha256':sha(Path(__file__))}
 if len(json.dumps(report).encode())>900000:raise ValueError('Compact audit exceeds summary ceiling')
 budget.json(out/'fm-resource-inputs.json',report);print(json.dumps({'status':report['status'],'available':report['available'],'units':len(records),'counts':sorted(set(r.get('count') for r in records if r['status']=='available')),'pilot':pilot}));return budget.finish()
if __name__=='__main__':raise SystemExit(main())
