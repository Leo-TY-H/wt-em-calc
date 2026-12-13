"""Read the installed VROMFS filename index without extracting its payload files.

Container format references: wt_blk vromf/{binary_container,inner_container}.rs
and GaijinEntertainment/DagorEngine prog/dagorInclude/supp/dag_zstdObfuscate.h.
This only reads resource containers. It models no game mechanics.
"""
import hashlib,json,struct,sys
from pathlib import Path
import zstandard
from common import ROOT,references,sha

def read_index(path,with_payload=False):
 raw=Path(path).read_bytes();magic,platform,plain_size,packed=struct.unpack_from('<4sIII',raw)
 if magic not in (b'VRFx',b'VRFs'):raise ValueError('Unsupported container header')
 mode=packed>>26;size=packed&0x3ffffff;offset=16;version=None
 if magic==b'VRFx':
  length,flags=struct.unpack_from('<HH',raw,16)
  if length!=8:raise ValueError('Unsupported extended header')
  version='.'.join(str(x) for x in raw[20:24][::-1]);offset=24
 if mode not in (0x10,0x20,0x30):raise ValueError('Unsupported packing mode')
 payload=bytearray(raw[offset:offset+(size or plain_size)])
 if mode!=0x20:
  pattern=(0xaa55aa55,0xf00ff00f,0xaa55aa55,0x12481248)
  def xor(start,words):
   key=struct.pack('<4I',*words)
   for i,value in enumerate(key):payload[start+i]^=value
  if len(payload)>=16:xor(0,pattern)
  if len(payload)>=32:xor((len(payload)&0x3fffffc)-16,pattern[::-1])
  if plain_size>512000000:raise ValueError('Container exceeds in-memory inspection ceiling')
  payload=zstandard.ZstdDecompressor().decompress(payload,max_output_size=plain_size)
 if len(payload)!=plain_size:raise ValueError('Container length mismatch')
 if mode==0x30 and hashlib.md5(payload).digest()!=raw[offset+size:offset+size+16]:raise ValueError('Container checksum mismatch')
 names,n=struct.unpack_from('<II',payload);data,count=struct.unpack_from('<II',payload,16)
 if n!=count or n>1000000 or names+8*n>len(payload) or data+16*n>len(payload):raise ValueError('Index bounds')
 rows=[]
 for i in range(n):
  at=struct.unpack_from('<Q',payload,names+8*i)[0]
  if at>=len(payload):raise ValueError('Name offset')
  end=payload.find(b'\0',at)
  if end<at:raise ValueError('Unterminated name')
  name=bytes(payload[at:end]);name='nm' if name.startswith(b'\xff?nm') else name.decode()
  start,length=struct.unpack_from('<II',payload,data+16*i)
  if start+length>len(payload):raise ValueError('Payload bounds')
  rows.append({'path':name.lstrip('/'),'offset':start,'stored_bytes':length})
 report={'archive':str(Path(path).resolve()),'sha256':sha(path),'version':version,'count':n,'uncompressed_container_bytes':len(payload),'entries':rows}
 return (report,payload) if with_payload else report

def main():
 _,Budget=references(sys.argv[1]);out=ROOT/'outputs/seeker-cm';b=Budget(out,'installed-index')
 report=read_index(sys.argv[2]);b.json(out/'installed-index.json.gz',report,kind='diagnostic')
 rockets=[r for r in report['entries'] if r['path'].lower().startswith('gamedata/weapons/rocketguns/') and r['path'].endswith('.blk')]
 print(json.dumps({'version':report['version'],'archive_entries':report['count'],'rocketgun_entries':len(rockets),'rocketgun_stored_bytes':sum(r['stored_bytes'] for r in rockets),'scripts':[r['path'] for r in report['entries'] if r['path'].endswith(('.das','.das.bin','.nut'))][:15]}))
 return b.finish()
if __name__=='__main__':raise SystemExit(main())
