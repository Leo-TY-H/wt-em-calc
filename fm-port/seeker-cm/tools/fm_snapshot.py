"""Read-only FMSN/FM OV inspection using the supplied runtime's format.

No snapshot or runtime copies are written. This reader is for input-availability
audits, not a replacement for fm_start's full semantic/P2 validation.
"""
import hashlib,json,struct
from bisect import bisect_right

class Reader:
 def __init__(self,data):self.data=memoryview(data);self.at=0
 def take(self,n):
  if n<0 or self.at+n>len(self.data):raise ValueError('Truncated snapshot')
  v=self.data[self.at:self.at+n];self.at+=n;return v
 def unpack(self,fmt):return struct.unpack(fmt,self.take(struct.calcsize(fmt)))
 def end(self):
  if self.at!=len(self.data):raise ValueError('Trailing section bytes')

def sections(raw):
 r=Reader(raw);magic,version,flags,count=r.unpack('<4sIII')
 if magic!=b'FMSN' or version!=1 or count not in (11,12):raise ValueError('Snapshot format')
 result={};order=[b'STMP',b'REGN',b'ARNA',b'BLKS',b'KERN',b'THRD',b'SLOT',b'IMPT',b'METH',b'SESS',b'RODG',b'HOST']
 for i in range(count):
  tag,encoding,length=r.unpack('<4sIQ')
  if tag!=order[i] or encoding:raise ValueError('Snapshot section order/encoding')
  result[tag]=r.take(length)
 if bytes(r.take(4))!=b'END.':raise ValueError('Snapshot end marker')
 r.end();return result

def overlay(base,base_digest,raw):
 r=Reader(raw);magic,version,flags,count=r.unpack('<4sIII');expected_base=bytes(r.take(32));expected_target=bytes(r.take(32));target_size,=r.unpack('<Q')
 if magic!=b'FMOV' or version!=1 or flags or expected_base!=bytes.fromhex(base_digest):raise ValueError('Overlay identity')
 result={};hasher=hashlib.sha256();hasher.update(struct.pack('<4sIII',b'FMSN',1,0,count));size=16
 for i in range(count):
  tag,mode,length=r.unpack('<4sIQ');original=base.get(tag);data=None
  if mode==0:
   if original is None or len(original)!=length:raise ValueError('Overlay KEEP size')
   data=original
  elif mode==1:data=r.take(length)
  elif mode==2:
   page_size,n=r.unpack('<II')
   if page_size!=4096 or original is None:raise ValueError('Overlay page source')
   data=bytearray(length);have=min(len(original),length);data[:have]=original[:have]
   for j in range(n):
    page,=r.unpack('<I');at=page*page_size
    if at>=length:raise ValueError('Overlay page bounds')
    width=min(page_size,length-at);data[at:at+width]=r.take(width)
  else:raise ValueError('Overlay encoding')
  hasher.update(struct.pack('<4sIQ',tag,0,length));hasher.update(data);size+=16+length;result[tag]=data
 if bytes(r.take(4))!=b'END.':raise ValueError('Overlay end marker')
 r.end();hasher.update(b'END.');size+=4
 if size!=target_size or hasher.digest()!=expected_target:raise ValueError('Reconstructed snapshot identity')
 return result,hasher.hexdigest()

class Snapshot:
 def __init__(self,s):
  self.sections=s;self.stamp=json.loads(bytes(s[b'STMP']));self.unit=struct.unpack_from('<Q',s[b'SESS'])[0]
  self.arena_base,self.arena_end=struct.unpack_from('<QQ',s[b'ARNA']);self.arena=memoryview(s[b'ARNA'])[16:]
  if len(self.arena)!=self.arena_end-self.arena_base:raise ValueError('Arena size')
  r=Reader(s[b'BLKS']);n,=r.unpack('<Q');self.blocks=[r.unpack('<QQQ') for _ in range(n)];r.end();self.block_starts=[b[0] for b in self.blocks]
  r=Reader(s[b'REGN']);n,=r.unpack('<I');self.regions=[]
  for i in range(n):
   address,size,flags,index,length=r.unpack('<QQIIH');name=bytes(r.take(length)).decode();mode,=r.unpack('<I')
   if flags&4:address=0x7ff640000000+index*0x1000
   data=None;pages={}
   if mode==0:data=r.take(size)
   elif mode==2:r.take(32)
   elif mode==3:
    count,=r.unpack('<I')
    for j in range(count):
     page,=r.unpack('<I');at=page*4096
     if at>=size:raise ValueError('Region page bounds')
     pages[page]=r.take(min(4096,size-at))
   elif mode!=1:raise ValueError('Region encoding')
   self.regions.append((address,size,mode,data,pages,name))
  r.end()
 def read(self,address,n):
  if self.arena_base<=address<self.arena_end:
   i=bisect_right(self.block_starts,address)-1
   if i<0 or address+n>self.blocks[i][0]+self.blocks[i][1]:raise ValueError(f'Read outside allocated heap block {address:x}+{n}')
   off=address-self.arena_base;return bytes(self.arena[off:off+n])
  for base,size,mode,data,pages,name in self.regions:
   if base<=address and address+n<=base+size:
    off=address-base
    if mode==0:return bytes(data[off:off+n])
    if mode==1:return bytes(n)
    if mode==2:raise ValueError(f'Hash-only region {name}')
    result=bytearray()
    while n:
     page=off//4096;within=off%4096;width=min(n,4096-within);data=pages.get(page)
     result.extend(data[within:within+width] if data is not None else bytes(width));off+=width;n-=width
    return bytes(result)
  raise ValueError(f'Unmapped guest range {address:x}+{n}')
 def values(self,address,fmt):return struct.unpack(fmt,self.read(address,struct.calcsize(fmt)))
 def scalar(self,address,fmt):return self.values(address,fmt)[0]
