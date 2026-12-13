"""Bounded current collision metadata for aircraft signatures/aim parts.

Read installed GRP streams in place. Retain the108-byte native header and only
required node/state/matrix records; never retain mesh vertices or model packs.
Current loader/serialization instruction identities are checked before reading.
"""
import argparse,base64,gzip,hashlib,json,math,struct
from pathlib import Path
import zstandard
from common import ROOT,current_pe,references,sha
from cm_skeletons import exact
CLASS=0xace50000
SIZES=(64,48,48,48,1,1,2,28,16,1,1)
MAX_STREAM=16000000
def entries(path,wanted):
 size=path.stat().st_size;result={}
 with path.open('rb') as f:
  h=exact(f,0,48,size)
  if h[:4]!=b'GRP2' or struct.unpack_from('<I',h,12)[0]+16!=size:raise ValueError('GRP bounds/header')
  names,nc=struct.unpack_from('<II',h,16);records,rc=struct.unpack_from('<II',h,32)
  if nc>1000000 or rc>1000000:raise ValueError('GRP directory ceiling')
  rows=list(struct.iter_unpack('<IIHH',exact(f,records,rc*12,size)));starts=sorted({r[1] for r in rows}|{size});ends=dict(zip(starts,starts[1:]))
  for cls,start,rid,_ in rows:
   if cls!=CLASS:continue
   if rid>=nc or start not in ends:raise ValueError('Collision resource extent')
   at=struct.unpack('<I',exact(f,names+rid*4,4,size))[0];text=exact(f,at,min(512,size-at),size);zero=text.find(b'\0')
   if zero<0:raise ValueError('Collision resource name')
   name=text[:zero].decode()
   if name not in wanted:continue
   if ends[start]-start>MAX_STREAM:raise ValueError('Packed collision stream ceiling')
   if name in result:raise ValueError('Duplicate resource in pack')
   result[name]=(start,ends[start]-start)
 return result
class Cursor:
 def __init__(self,data):self.data=data;self.position=0
 def read(self,n):
  if n<0 or self.position+n>len(self.data):raise ValueError('Collision stream extent')
  result=self.data[self.position:self.position+n];self.position+=n;return result
 def skip(self,n):
  if n<0 or self.position+n>len(self.data):raise ValueError('Collision stream skip extent')
  self.position+=n
def signed(v):return v-0x100000000 if v&0x80000000 else v
def shift(v,left,right):return signed((v<<left)&0xffffffff)>>right
def skip_bvh(c):
 #1451cabb0 header;1451cb160 vertex array;1451cb540 recursive disk tags;
 #1451cad50 optional u16 leaf-order array. Geometry is deliberately not built.
 header=c.read(40);magic,version,tree_bytes,vertices=struct.unpack_from('<4I',header)
 version_low=version&0xffff
 if magic!=0x694c4264 or version_low not in (1,2) or header[6:8]!=b'\x08\x1c':raise ValueError('Unsupported current BVH header')
 if not tree_bytes or not vertices or ((tree_bytes+7)&~7)+vertices*8>=0x3fffffd:raise ValueError('BVH header size')
 leaf_order=struct.unpack('<I',c.read(4))[0] if version_low>=2 else 0
 if leaf_order not in (0,1):raise ValueError('BVH leaf-order flag')
 c.skip(vertices*8);decoded=leaves=triangles=0
 def node(depth):
  nonlocal decoded,leaves,triangles
  if depth>=0x101:raise ValueError('BVH recursion depth')
  tag=c.read(1)[0]
  if ((tag+3)&255)<=3:
   decoded+=28;leaves+=1
   if decoded>tree_bytes:raise ValueError('BVH decoded extent')
   if tag in (253,254):a,b=struct.unpack('<2I',c.read(8));d,e=(1<<29 if tag==253 else 0),0
   else:a,b,d,e=struct.unpack('<4I',c.read(16))
   if not a&0x80000000:raise ValueError('BVH leaf marker')
   if tag==255:
    if (a&0x7fffffff)|b|d|e:raise ValueError('BVH empty leaf')
    return
   base=b&0xffffff
   if base>=vertices:raise ValueError('BVH vertex base')
   i0=shift(a,19,19);i1=shift(a,6,19);i2=signed((b&0xff000000)|((a>>7)&0xf80000))>>19
   i3=shift(d,3,19);i4=shift(e,19,19);i5=shift(e,6,19)
   if not all(0<=base+i<vertices for i in (i0,i1,i2)):raise ValueError('BVH first triangle indices')
   triangles+=1+(i2!=i1)
   if i3!=i4:
    second=base+(d&0xffff)
    if not all(0<=second+i<vertices for i in (0,i3,i4)):raise ValueError('BVH second triangle indices')
    triangles+=1+(i5!=i4)
    if i5!=i4 and not 0<=second+i5<vertices:raise ValueError('BVH fourth triangle index')
  else:
   decoded+=16
   if decoded>tree_bytes:raise ValueError('BVH branch extent')
   for _ in range(tag):node(depth+1)
 while decoded<tree_bytes:node(0)
 if decoded!=tree_bytes:raise ValueError('BVH tree extent')
 if leaf_order:c.skip(leaves*2)
 return {'vertices_omitted':vertices,'triangles_omitted':triangles,'tree_nodes_decoded_bytes':decoded,'leaf_records':leaves}
def decode(raw):
 if len(raw)<8:raise ValueError('Collision envelope')
 magic,tag=struct.unpack_from('<II',raw);length=tag&0x3fffffff
 if magic!=0xace50003 or tag>>30!=1 or length>len(raw)-8:raise ValueError('Unsupported collision envelope')
 data=zstandard.ZstdDecompressor().decompress(raw[8:8+length],max_output_size=MAX_STREAM);c=Cursor(data);header=c.read(108)
 fields=struct.unpack_from('<11I',header,64);count=fields[0]
 if count>0x8000 or fields[1]!=count or fields[2] not in (0,count) or fields[5]:raise ValueError('Native collision section counts')
 flags=struct.unpack_from('<I',header,60)[0]
 if fields[3]!=(count if flags&4 else 0):raise ValueError('Collision optional matrix count')
 values=struct.unpack_from('<15f',header)
 if not all(math.isfinite(x) for x in values):raise ValueError('Nonfinite native collision header')
 states=c.read(count*8);nodes=c.read(count*48);sections={};mesh_count=vertex_count=triangle_count=0
 for section in range(11):
  if section in (0,5):continue
  if section==4:
   for i in range(count):
    elements=struct.unpack_from('<I',nodes,i*48+4)[0]
    if not elements:continue
    transform=c.read(36)
    if not all(math.isfinite(x) for x in struct.unpack('<9f',transform)):raise ValueError('Nonfinite mesh quantization')
    stats=skip_bvh(c)
    if stats['triangles_omitted']*3!=elements:raise ValueError('Native mesh triangle-count gate')
    mesh_count+=1;vertex_count+=stats['vertices_omitted'];triangle_count+=stats['triangles_omitted']
  else:sections[section]=c.read(fields[section]*SIZES[section])
 for section in (9,10):
  if sections[section] and sections[section][-1]!=0:raise ValueError('Native string pool terminator')
 extensions=[]
 while c.position<len(data):
  kind,length=struct.unpack('<2I',c.read(8))
  if not kind or length>0x10000000:raise ValueError('Native extension bounds')
  start=c.position;c.skip(length);extensions.append({'kind':kind,'bytes':length,'sha256':hashlib.sha256(data[start:start+length]).hexdigest()})
 names=[]
 for i in range(count):
  row=nodes[i*48:(i+1)*48];name=struct.unpack_from('<I',row)[0];node_id,parent=struct.unpack_from('<H2xH',row,8)
  if row[19]>5 or name>=len(sections[9]) or (parent!=65535 and parent>=count):raise ValueError('Native node metadata gate')
  end=sections[9].find(b'\0',name)
  if end<0:raise ValueError('Native node name terminator')
  box=struct.unpack_from('<7f',row,20)
  if not all(math.isfinite(v) for v in box) or any(box[j]>box[j+3] for j in range(3)):raise ValueError('Native node bounds gate')
  names.append(sections[9][name:end].decode())
 return {'header':header,'states':states,'nodes':nodes,'sections':sections,'names':names,'counts':fields,
  'stream_sha256':hashlib.sha256(data).hexdigest(),'stream_bytes':len(data),'mesh_payloads_omitted':mesh_count,'vertices_omitted':vertex_count,'triangles_omitted':triangle_count,'extensions':extensions}
def configured_names(doc):
 found=[]
 def visit(x):
  if isinstance(x,dict):
   for k,v in x.items():
    if k=='aimNodesNames':found.append(v)
    visit(v)
  elif isinstance(x,list):
   for v in x:visit(v)
 visit(doc)
 if len(found)>1:raise ValueError('Ambiguous aircraft aimNodesNames scope')
 if not found:return None
 value=found[0]
 if not isinstance(value,dict):raise ValueError('Aim names block type')
 names=[]
 for v in value.values():
  for item in v if isinstance(v,list) else [v]:
   if not isinstance(item,str):raise ValueError('Aim name entry type')
   names.append(item)
 return names
def retain(d,names,explicit):
 rows=d['nodes'];count=len(d['names'])
 #144ca56d0 passes the current loop index to144ca7590;144ca775d writes
 #that index to runtime+24. The aim-name producer reads this field, NOT
 #runtime+0 (disk+8, a separate authored identifier).
 effective=list(d['names'])
 indices=[i for name in names for i,text in enumerate(effective) if (text==name if explicit else text.startswith(name))]
 selected=set(indices)
 for i in tuple(selected):
  seen=set()
  while i!=65535:
   if i in seen:raise ValueError('Collision node ancestry cycle')
   seen.add(i);selected.add(i);i=struct.unpack_from('<H',rows,i*48+12)[0]
 required=[]
 for i in sorted(selected):
  row={'index':i,'name':d['names'][i],'effective_name':effective[i],
       'node48_base64':base64.b64encode(rows[i*48:(i+1)*48]).decode(),
       'state8_base64':base64.b64encode(d['states'][i*8:(i+1)*8]).decode()}
  for section in (1,2,3):
   if d['counts'][section]:row['matrix'+str(section)+'_base64']=base64.b64encode(d['sections'][section][i*48:(i+1)*48]).decode()
  required.append(row)
 return {'header108_base64':base64.b64encode(d['header']).decode(),'bbox_f32_bits':list(struct.unpack_from('<6I',d['header'],32)),
  'node_count':count,'aim_indices':indices,'required_nodes':required,'explicit_names':explicit,'name_policy':names,
  'node_name_map':[{'index':i,'name':name,'effective_name':effective[i]} for i,name in enumerate(d['names'])],
  'source_shape_sections':{str(k):{'count':d['counts'][k],'sha256':hashlib.sha256(d['sections'][k]).hexdigest()} for k in (6,7,8)},
  **{k:d[k] for k in ('stream_sha256','stream_bytes','mesh_payloads_omitted','vertices_omitted','triangles_omitted','extensions')},
  'scope':'Exact source bbox, selected node records and collision ancestry. No rendered-mesh bounds or reconstructed animation. Nonzero convex/shape sections require their selected-node binding before use.'}
def main():
 ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--references',type=Path,required=True);ap.add_argument('--game',type=Path,required=True);ap.add_argument('--binary',type=Path,required=True);ap.add_argument('--pilot',action='store_true');a=ap.parse_args()
 out=ROOT/'outputs/seeker-cm';plan=json.loads((out/'connected-mechanisms-plan.json').read_text());_,Budget=references(a.references)
 ledger=json.loads((out/'.benchmark-output.json').read_text())
 if ledger['total_limit']!=plan['ceiling_bytes']:raise ValueError('Retained budget must be restored')
 budget=Budget(out,'ir-world-aircraft-inputs-pilot' if a.pilot else 'ir-world-aircraft-inputs',limits={'summary':1000000,'diagnostic':25000000,'total':plan['ceiling_bytes']},reason=plan['purpose'])
 pe=current_pe(a.references,a.binary)
 if struct.unpack('<11I',pe.read(0x147336ec0,44))!=SIZES:raise ValueError('Current collision section table differs')
 code={hex(start):hashlib.sha256(pe.read(start,end-start)).hexdigest() for start,end in ((0x144ca5100,0x144ca5dc8),(0x144ca7590,0x144ca7769),(0x1451cabb0,0x1451cad1e),(0x1451cad50,0x1451cb02c),(0x1451cb540,0x1451cbdf8))}
 catalogue=json.loads(gzip.decompress((out/'cm-catalogue.json.gz').read_bytes()));units=catalogue['aircraft'];units=[u for u in units if u['id']=='f_16c_block_50'] if a.pilot else units
 params_path=out/'installed/config/gameparams.json.gz';params=json.loads(gzip.decompress(params_path.read_bytes()));defaults=params['tankAimNodesNames']['node'];defaults=[defaults] if isinstance(defaults,str) else defaults
 models={};unit_rows=[]
 for unit in units:
  model=unit['model'];path=out/'installed/gamedata/flightmodels'/(unit['id']+'.json.gz');doc=json.loads(gzip.decompress(path.read_bytes()));names=configured_names(doc);policy=(names is not None,tuple(defaults if names is None else names))
  if model in models and models[model]!=policy:raise ValueError('Different per-unit aim policy requires separate instance records')
  models[model]=policy;unit_rows.append({'id':unit['id'],'model':model,'aircraft_asset_sha256':sha(path)})
 wanted={m+'_collision' for m in models};game=a.game.resolve();paths=list((game/'content/base/res/aircrafts').glob('*logic.grp'))+[game/'content/base/res/aircraft_logic.grp']+list((game/'patch/content/base/res/aircrafts').glob('*logic.grp'))+[game/'patch/content/base/res/aircraft_logic.grp'];found={}
 for path in sorted(set(paths)):
  if not path.is_file():continue
  for name,span in entries(path,wanted).items():found.setdefault(name,[]).append((path,span))
 results={};failures=[];pack_hashes={};total_bytes=0
 for model,(explicit,names) in sorted(models.items()):
  try:
   streams=[]
   for path,(offset,length) in found.get(model+'_collision',[]):
    with path.open('rb') as f:raw=exact(f,offset,length,path.stat().st_size)
    if path not in pack_hashes:pack_hashes[path]=sha(path)
    streams.append((raw,{'path':str(path),'pack_sha256':pack_hashes[path],'offset':offset,'bytes':length,'packed_sha256':hashlib.sha256(raw).hexdigest()}))
   if not streams:raise ValueError('Missing current collision resource')
   if len({p['packed_sha256'] for _,p in streams})!=1:raise ValueError('Different base/patch resource streams; priority unresolved')
   decoded=decode(streams[0][0]);row=retain(decoded,names,explicit);row['provenance']=[p for _,p in streams];encoded=json.dumps(row,separators=(',',':')).encode();total_bytes+=len(encoded)
   if total_bytes>4000000:raise ValueError('Compact metadata ceiling reached')
   results[model]=row
  except (ValueError,struct.error,zstandard.ZstdError) as exc:failures.append({'model':model,'cause':str(exc)})
 payload={'units':unit_rows,'models':results,'failures':failures,'gameparams_sha256':sha(params_path),'original_code_sha256':code,'source_sha256':sha(Path(__file__))}
 encoded=json.dumps(payload,separators=(',',':')).encode();estimate=len(encoded)*len(catalogue['aircraft']) if a.pilot else len(encoded)
 if estimate>12000000:raise ValueError('Pilot projected metadata exceeds finite12 MB reserve')
 name='ir-world-aircraft-inputs-pilot' if a.pilot else 'ir-world-aircraft-inputs'
 if not budget.json(out/(name+'.json.gz'),payload,kind='diagnostic'):raise ValueError('Required collision metadata evidence missing')
 summary={'status':'inputs_collected' if not failures else 'incomplete_inputs','aircraft':len(unit_rows),'models':len(results),'failures':failures,'raw_json_bytes':len(encoded),'pilot_projected_json_bytes':estimate,
  'compressed_bytes':(out/(name+'.json.gz')).stat().st_size,'retained_paths':[name+'.json.gz',name+'-summary.json'],
  'required_nodes':sum(len(v['required_nodes']) for v in results.values()),'aim_entries':sum(len(v['aim_indices']) for v in results.values()),'meshes_not_retained':sum(v['mesh_payloads_omitted'] for v in results.values()),
  'evidence_boundary':'Current collision bbox/header and selected asset inputs. Animation/damage mutation and numerical node-bounds producer not certified by extraction.',
  'source_sha256':payload['source_sha256'],'evidence_sha256':sha(out/(name+'.json.gz')),'original_code_sha256':code}
 budget.json(out/(name+'-summary.json'),summary);print(json.dumps(summary));return max(budget.finish(),bool(failures))
if __name__=='__main__':raise SystemExit(main())
