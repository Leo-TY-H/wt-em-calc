"""Audit signature-input availability in existing live snapshots, read-only.

Reuses the one immutable base in RAM. Keeps only scalar findings and source
identities, never another FM snapshot, runtime or model-data copy.
"""
import argparse,gzip,hashlib,io,json,struct
from pathlib import Path
from common import ROOT,references,sha
from fm_snapshot import Snapshot,sections,overlay

def digest(data):return hashlib.sha256(data).hexdigest()
def inflate(data,size):
 with gzip.GzipFile(fileobj=io.BytesIO(data)) as f:raw=f.read(size+1)
 if len(raw)!=size:raise ValueError('Declared decompressed length differs')
 return raw

def inspect(s):
 fm=s.scalar(s.unit+0x3030,'<Q');owner=s.scalar(fm+0x55a0,'<Q');count=s.scalar(owner+0x25f78,'<I');propellers=s.scalar(owner+0x26000,'<I')
 result={'unit_address':hex(s.unit),'fm_address':hex(fm),'engine_count':count,'propeller_count':propellers,
  'altitude':s.scalar(fm+0x1560,'<d'),'longitudinal_speed':s.scalar(fm+0x1618,'<d'),
  'mach_8464':s.scalar(fm+0x8464,'<f'),'field_7530':s.scalar(fm+0x7530,'<f'),'field_7558':s.scalar(fm+0x7558,'<f'),'engines':[]}
 if count>16:raise ValueError('Engine count exceeds native 80-byte state capacity; needs separate investigation')
 for i in range(count):
  e=s.scalar(owner+0x25f80+8*i,'<Q');p=s.scalar(e,'<Q');pose=s.scalar(e+8,'<Q');kind=s.scalar(p,'<B')
  record={'kind':kind,'omega':s.scalar(e+0x28,'<f'),'afterburner':s.scalar(e+0xbc,'<B'),'nozzle_flag':s.scalar(e+0x12,'<B'),
   'position':s.values(pose+4,'<3f'),'axis':s.values(pose+0x10,'<3f')}
  fields=[(off,s.read(p+off,n)) for off,n in ((0,1),(0xc,8),(0x144,4),(0x15c,4),(0x1e4,4),(0x1ec,4),(0x24a,1))]
  record['loaded_property_fields_sha256']=digest(b''.join(struct.pack('<I',o)+v for o,v in fields))
  if kind>=2 and record['nozzle_flag']==1:
   nozzles=s.scalar(e+0x328,'<Q');n=s.scalar(nozzles,'<I')
   if n>128:raise ValueError('Unexpected nozzle count; audit storage requires reviewed size')
   record['nozzle_count']=n;record['nozzle_positions_sha256']=digest(b''.join(s.read(nozzles+0x2c+j*0x198,12) for j in range(n)))
  if kind in (2,5,6):
   t=s.scalar(e+0x320,'<Q');ni=s.scalar(t+0x10,'<I');nj=s.scalar(t+0x30,'<I');nc=s.scalar(t+0x60,'<I');nm=s.scalar(t+0xa8,'<I');enabled=s.scalar(t+0xb0,'<I')
   if max(ni,nj,nc,nm)>100000:raise ValueError('Unexpected turbine table count; needs reviewed storage bound')
   pieces=[s.read(t+0x38,20),s.read(t+0x70,4)]
   for offset,n,stride in ((0,ni,4),(0x20,nj,4),(0x50,nc,16),(0x98,nm,12)):
    if n:pieces.append(s.read(s.scalar(t+offset,'<Q'),n*stride))
   # Mode records are inline and accessed by row indices, not row order.
   if nm:
    mode_rows=s.values(s.scalar(t+0x98,'<Q'),'<'+('ffI'*nm));max_index=max(mode_rows[j*3+2] for j in range(nm))
    if max_index>100000:raise ValueError('Unexpected turbine mode index')
    pieces.append(s.read(t+0xb4,(max_index+1)*20))
   record['turbine']={'density_count':ni,'speed_count':nj,'cell_count':nc,'mode_count':nm,'modes_enabled':enabled,
    'bases':s.values(t+0x38,'<4f'),'maximum_afterburner':s.scalar(t+0x48,'<f'),'maximum_omega':s.scalar(t+0x70,'<f'),'input_sha256':digest(b''.join(pieces))}
  result['engines'].append(record)
 return result

def main():
 ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--live',type=Path,required=True);ap.add_argument('--references',type=Path,required=True);ap.add_argument('--source',type=Path,required=True);a=ap.parse_args()
 _,Budget=references(a.references);out=ROOT/'outputs/seeker-cm';budget=Budget(out,'fm-signature-input-audit')
 root=a.live/'app/live/fm';manifest=json.loads((root/'manifest.json').read_text());units=json.loads((root/'units.json').read_text());meta=manifest['snapshot'];parts=[];inputs={}
 for row in meta['parts']:
  p=root/row['path'];raw=p.read_bytes()
  if len(raw)!=row['bytes'] or digest(raw)!=row['sha256']:raise ValueError('Base part identity '+str(p))
  parts.append(raw);inputs[str(p)]=row['sha256']
 base=inflate(b''.join(parts),meta['raw_bytes']);parts.clear();base_digest=digest(base)
 if base_digest!=meta['raw_sha256'] or base_digest!=units['base_raw_sha256']:raise ValueError('Base snapshot identity')
 base_sections=sections(base);records=[];pilot=None
 for u in units['units']:
  item={'id':u['id'],'snapshot_sha256':base_digest};data=base_sections;ov=u.get('overlay')
  try:
   if ov:
    p=root/ov['path'];packed=p.read_bytes()
    if len(packed)!=ov['bytes'] or digest(packed)!=ov['sha256']:raise ValueError('Overlay file identity')
    inputs[str(p)]=ov['sha256'];raw=inflate(packed,ov['raw_bytes'])
    if digest(raw)!=ov['raw_sha256']:raise ValueError('Overlay raw identity')
    data,h=overlay(base_sections,base_digest,raw)
    if h!=ov['target_sha256']:raise ValueError('Overlay target manifest identity')
    item['snapshot_sha256']=h
   s=Snapshot(data);item['inputs']=inspect(s);item['status']='available';del s
  except Exception as exc:item.update(status='open',cause=str(exc)[:500])
  records.append(item)
  if pilot is None:
   pilot={'case':u['id'],'summary_bytes':len(json.dumps(item).encode()),'projected_all_rows_bytes':len(json.dumps(item).encode())*len(units['units'])}
   if pilot['projected_all_rows_bytes']>850000:raise ValueError('Pilot exceeds summary reserve; redesign representation before broad run')
  if len(records)%16==0:print(json.dumps({'units':len(records),'open':sum(x['status']=='open' for x in records)}),flush=True)
  del data
 for p in (root/'manifest.json',root/'units.json',a.source/'README.md',a.source/'port/src.sha256',a.source/'port/src/runtime/src/rt_snapshot.cpp',a.source/'port/src/runtime/src/fm_api.cpp'):inputs[str(p)]=sha(p)
 report={'scope':'Signature input availability at snapshot tick zero; no claim of current-build FM equivalence or later-tick maintenance. Field mappings require current binary and source provenance.','base_sha256':base_digest,'units':records,'pilot':pilot,'inputs':inputs,
  'available':sum(r['status']=='available' for r in records),'open':sum(r['status']=='open' for r in records),'snapshots_written':0,'source_changes':0}
 budget.json(out/'fm-input-audit.json',report);print(json.dumps({k:v for k,v in report.items() if k not in ('units','inputs')}));return budget.finish()
if __name__=='__main__':raise SystemExit(main())
