"""Read current installed emitter-node inputs without copying model packs.

Retain only required emitter records and their ancestors, in one compressed
catalogue. No world matrix is synthesized: current native transform consumers
must be bound separately. Existing skeleton JSONs supply pack-name hints only.
"""
import argparse,base64,gzip,hashlib,json,struct
from pathlib import Path
import zstandard
from common import ROOT,references,sha
CLASS=0x56f81b6d

def exact(f,offset,size,limit):
 if offset<0 or size<0 or offset+size>limit:raise ValueError('GRP read bounds')
 f.seek(offset);data=f.read(size)
 if len(data)!=size:raise ValueError('Truncated GRP read')
 return data

def entries(path,wanted):
 size=path.stat().st_size;result={}
 with path.open('rb') as f:
  head=exact(f,0,48,size)
  if head[:4]!=b'GRP2' or struct.unpack_from('<I',head,12)[0]+16!=size:raise ValueError('Unsupported GRP header '+str(path))
  names,nc=struct.unpack_from('<II',head,16);records,rc=struct.unpack_from('<II',head,32)
  if nc>1000000 or rc>1000000:raise ValueError('GRP directory count ceiling')
  raw=exact(f,records,12*rc,size);rows=list(struct.iter_unpack('<IIHH',raw));starts=sorted({r[1] for r in rows}|{size});ends=dict(zip(starts,starts[1:]))
  for cls,start,rid,_ in rows:
   if cls!=CLASS:continue
   if rid>=nc or start not in ends:raise ValueError('Skeleton resource directory entry')
   name_at=struct.unpack('<I',exact(f,names+rid*4,4,size))[0]
   name_raw=exact(f,name_at,min(512,size-name_at),size);zero=name_raw.find(b'\0')
   if zero<0:raise ValueError('Resource name length ceiling')
   name=name_raw[:zero].decode('utf-8')
   if name not in wanted:continue
   if ends[start]-start>2097152:raise ValueError('Skeleton stream ceiling')
   if name in result:raise ValueError('Duplicate skeleton resource in pack')
   result[name]=(start,ends[start]-start)
 return result

def selected_tree(raw,emitters):
 if len(raw)<8:raise ValueError('Skeleton header')
 flags,count=struct.unpack_from('<II',raw);size=flags&0xfffff;compressed=bool(count&0x80000000);count&=0x7fffffff
 if not 0<count<=65535 or size<count*160:raise ValueError('Skeleton record extent')
 if compressed:
  tag=struct.unpack_from('<I',raw,8)[0];length,method=tag&0x3fffffff,tag>>30
  if method!=1 or length>len(raw)-12:raise ValueError('Skeleton compression')
  data=zstandard.ZstdDecompressor().decompress(raw[12:12+length],max_output_size=size)
 else:data=raw[8:8+size]
 if len(data)!=size:raise ValueError('Skeleton payload size')
 names=[];parents=[]
 for i in range(count):
  parent,name=struct.unpack_from('<i4xI',data,i*160+144)
  if not count*160<=name<size:raise ValueError('Skeleton name pointer')
  end=data.find(b'\0',name)
  if end<0:raise ValueError('Skeleton name terminator')
  names.append(data[name:end].decode('utf-8'))
  if parent in (-1,i*160):parents.append(None)
  elif parent<0 or parent%160 or parent//160>=count:raise ValueError('Skeleton parent pointer')
  else:parents.append(parent//160)
 if len(set(names))!=count:raise ValueError('Duplicate node names')
 by_name={}
 for i,name in enumerate(names):by_name.setdefault(name.casefold(),[]).append(i)
 selected=set();mapping={};missing=[]
 for emitter in sorted(emitters):
  hits=by_name.get(emitter.casefold(),[])
  if len(hits)!=1:missing.append({'emitter':emitter,'matches':hits});continue
  index=hits[0];mapping[emitter]=index;visiting=set()
  while index is not None:
   if index in visiting:raise ValueError('Cyclic emitter ancestry')
   visiting.add(index);selected.add(index);index=parents[index]
 nodes=[{'index':i,'name':names[i],'parent':parents[i],'record_base64':base64.b64encode(data[160*i:160*(i+1)]).decode()} for i in sorted(selected)]
 return {'node_count':count,'decoded_payload_bytes':size,'compressed':compressed,'emitter_indices':mapping,'missing_emitters':missing,'required_nodes':nodes,
  'record_layout':'160-byte original disk records; local matrix at +0, cached matrix +64, signed parent offset +144, name offset +152. Native current-build layout/transform consumer confirmation pending.'}

def main():
 ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--references',type=Path,required=True);ap.add_argument('--game',type=Path,required=True);ap.add_argument('--pilot',action='store_true');a=ap.parse_args()
 out=ROOT/'outputs/seeker-cm';_,Budget=references(a.references);budget=Budget(out,'cm-emitter-inputs');game=a.game.resolve();catalogue=json.loads(gzip.decompress((out/'cm-catalogue.json.gz').read_bytes()))
 units=catalogue['aircraft'];units=[u for u in units if u['id']=='f_16c_block_50'] if a.pilot else units
 models={};records=[];hints={};failures=[]
 for unit in units:
  model=unit.get('model');emitters=set()
  for mount in unit.get('mounts',[]):
   value=mount['entry'].get('emitter')
   if isinstance(value,str):emitters.add(value)
   elif value is not None:failures.append({'unit':unit['id'],'cause':'Non-string emitter declaration','value':value})
  records.append({'id':unit['id'],'model':model,'emitters':sorted(emitters)})
  if not isinstance(model,str) or Path(model).name!=model:raise ValueError('Model identity')
  models.setdefault(model,set()).update(emitters)
  reference=a.references/'references/aircraft-skeletons'/(model+'.json')
  if reference.exists():hints[model]=json.loads(reference.read_text())['provenance']
 wanted={m+'_skeleton' for m in models};found={};scanned=set();pack_hashes={}
 def scan(path):
  path=path.resolve()
  if path in scanned or not path.is_file():return
  if not path.is_relative_to(game):raise ValueError('Resource escaped installed game')
  scanned.add(path)
  for name,span in entries(path,wanted).items():found.setdefault(name,[]).append((path,span))
 candidates={game/h['grp_path'] for h in hints.values()}
 for path in sorted(candidates):scan(path)
 # Patch resources may replace a base stream; differing duplicates stay open
 # until the native resource-priority rule is recovered.
 for path in sorted((game/'patch/content/base/res/aircrafts').glob('*.grp')):scan(path)
 if wanted-set(found) and not a.pilot:
  for path in sorted((game/'content/base/res/aircrafts').glob('*.grp')):scan(path)
 result={}
 for model,emitters in sorted(models.items()):
  resources=found.get(model+'_skeleton',[])
  if not resources:failures.append({'model':model,'cause':'No installed skeleton resource'});continue
  streams=[]
  for path,(offset,length) in resources:
   with path.open('rb') as f:raw=exact(f,offset,length,path.stat().st_size)
   if path not in pack_hashes:pack_hashes[path]=sha(path)
   streams.append((raw,{'resource':model+'_skeleton','grp_path':path.relative_to(game).as_posix(),'grp_sha256':pack_hashes[path],'offset':offset,'bytes':length,'stream_sha256':hashlib.sha256(raw).hexdigest()}))
  if len({p['stream_sha256'] for _,p in streams})!=1:failures.append({'model':model,'cause':'Different installed base/patch resource streams; priority unverified','sources':[p for _,p in streams]});continue
  raw,provenance=streams[0]
  try:row=selected_tree(raw,emitters)
  except (ValueError,struct.error,zstandard.ZstdError) as exc:
   failures.append({'model':model,'cause':str(exc),'provenance':provenance});continue
  row['provenance']=provenance;row['identical_to_old_reference_stream']=hints.get(model,{}).get('stream_sha256')==provenance['stream_sha256'];result[model]=row
  if sum(len(json.dumps(v)) for v in result.values())>4000000:raise ValueError('Emitter evidence representation ceiling')
  if len(result)%24==0:print(json.dumps({'models_decoded':len(result)}),flush=True)
 payload={'units':records,'models':result,'failures':failures,'scope':'Current installed raw emitter records and ancestry. No synthesized world matrices, stale geometry substitution, or guessed missing-node pose.'}
 encoded=json.dumps(payload,separators=(',',':')).encode();projected=len(encoded)*96 if a.pilot else len(encoded)
 if projected>12000000:raise ValueError('Pilot representation exceeds finite reserve')
 if not budget.json(out/'cm-emitter-inputs.json.gz',payload,kind='diagnostic'):raise ValueError('Emitter evidence missing')
 missing=sum(len(v['missing_emitters']) for v in result.values())
 summary={'status':'pilot' if a.pilot else 'incomplete_inputs' if failures or missing else 'inputs_collected','aircraft':len(records),'models':len(result),'packs_hashed':len(pack_hashes),'packs_scanned':len(scanned),'emitter_names':sum(len(v['emitter_indices']) for v in result.values()),'retained_nodes':sum(len(v['required_nodes']) for v in result.values()),'missing_emitters':missing,'failures':failures,
  'raw_json_bytes':len(encoded),'pilot_projected_json_bytes':projected,'compressed_bytes':(out/'cm-emitter-inputs.json.gz').stat().st_size,'catalogue_sha256':sha(out/'cm-catalogue.json.gz'),'source_sha256':sha(Path(__file__)),
  'native_current_layout_and_transform':'UNVERIFIED','source':str(game),'evidence_sha256':sha(out/'cm-emitter-inputs.json.gz')}
 budget.json(out/'cm-emitter-inputs-summary.json',summary);print(json.dumps(summary));return budget.finish()
if __name__=='__main__':raise SystemExit(main())
