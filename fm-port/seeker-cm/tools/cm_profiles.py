"""Load all current live-aircraft CM signature options through original code."""
import argparse,gzip,hashlib,json,struct
from pathlib import Path
from common import ROOT,references,sha,BUILD,BINARY_SHA256
from signature_loader_oracle import SignatureLoaderOracle
from classification_oracle import ClassificationOracle

def main():
 ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--references',type=Path,required=True);ap.add_argument('--binary',type=Path,required=True);a=ap.parse_args()
 out=ROOT/'outputs/seeker-cm';_,Budget=references(a.references);budget=Budget(out,'current-cm-property-packets')
 catalogue=json.loads(gzip.decompress((out/'cm-catalogue.json.gz').read_bytes()));assets=json.loads((out/'installed-assets.json').read_text())
 oracle=SignatureLoaderOracle(a.references,a.binary);classifier=ClassificationOracle(a.references,a.binary)
 rows=[];packets=bytearray();failures=[];keys=set();pilot=None;found=sum(len(v['options']) for v in catalogue['launchers'].values())
 try:
  for asset,launcher in sorted(catalogue['launchers'].items()):
   info=assets['assets'][asset];raw=gzip.decompress((out/info['path']).read_bytes())
   if hashlib.sha256(raw).hexdigest()!=launcher['source_sha256']:raise ValueError('CM asset identity')
   definition=json.loads(raw)
   for option in launcher['options']:
    path=option['path'];node=definition
    for key in path:node=node[key]
    config=node['rocket'].get('signature',{})
    row={'asset':asset,'path':path+['rocket','signature'],'source_sha256':launcher['source_sha256'],'offset':len(packets),'config':config}
    try:
     packet=oracle.load_signature(config);keys.update(oracle.reads)
     marked=oracle.load_signature(config,padding=0x69)
     untouched=[i for i,(v,w) in enumerate(zip(packet,marked)) if v!=w]
     if untouched!=[0x33d,0x33e,0x33f,0x349,0x34a,0x34b]:raise ValueError('Unexpected constructor/loader untouched bytes '+str(untouched))
     weights=struct.unpack('<2i',classifier.classify(packet,bytes(8)));row['mixture_weights']={'flare':weights[0],'chaff':weights[1]}
     row['infrared_emissions']=[struct.unpack_from('<f',packet,0x24+28*i)[0] for i in range(10)]
     row['radar_multipliers']=[struct.unpack_from('<f',packet,0x13c+28*i)[0] for i in range(18)]
     row['is_cloud']=packet[0x33c];row['status']='original_loader_output';packets.extend(packet);rows.append(row)
    except Exception as exc:failures.append({'asset':asset,'path':path,'cause':str(exc)[:700]})
    if pilot is None:
     pilot={'packet_bytes_per_option':844,'projected_packet_bytes':844*found,'projected_summary_bytes':len(json.dumps(row).encode())*found}
     if pilot['projected_summary_bytes']>850000:raise ValueError('CM pilot summary budget')
 finally:oracle.math.close()
 budget.write(out/'cm-properties.bin',lambda f:f.write(packets),kind='diagnostic')
 report={'binary_build':BUILD,'binary_sha256':BINARY_SHA256,'resource_version':assets['resource_version'],'record_bytes':844,'loaded':len(rows),'found':sum(len(v['options']) for v in catalogue['launchers'].values()),'profiles':rows,'failures':failures,'pilot':pilot,'lookup_keys':sorted(keys),
  'original_code_sha256':{**oracle.hashes,**classifier.hashes},'packet_sha256':hashlib.sha256(packets).hexdigest(),'catalogue_sha256':sha(out/'cm-catalogue.json.gz'),
  'scope':'Original signature constructor/loader and weapon-loader mixture classification. Supplied decoded DataBlock key/name/format/allocation services. Zero-initialized padding. Geometry-derived RCS cache remains constructor zero: these are NOT complete radar-ready projectile packets.',
  'unverified':['Raw BLK decoding and wrong-type conversions','Parent application/override and group selection order','Geometry-derived RCS cache producer inputs','Actual loaded group accumulation and emission/consumption schedule'],
  'resolved_harness_failures':[{'affected_options':24,'symptom':'Unmapped allocator read at 143880507 before producing packets','cause':'Mapping original RIP-relative BSS data overwrote the supplied allocator global installed by the base oracle','fix':'Install the supplied allocator pointer after mapping the signature loader data; no original game instruction or numerical input changed'}],
  'sources':{str(p.relative_to(ROOT)):sha(p) for p in (Path(__file__),Path(__file__).with_name('signature_loader_oracle.py'),Path(__file__).with_name('classification_oracle.py'),Path(__file__).with_name('optical_loader_oracle.py'))},
  'status':'complete' if not failures and len(rows)==found else 'incomplete'}
 budget.json(out/'cm-properties.json',report);print(json.dumps({'loaded':len(rows),'found':report['found'],'failures':failures,'packet_bytes':len(packets),'mixture_classes':sorted(set(tuple(r['mixture_weights'].values()) for r in rows))}));return max(budget.finish(),report['status']!='complete')
if __name__=='__main__':raise SystemExit(main())
