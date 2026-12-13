"""Full current grouping helper and modification resolver over decoded BLKs.

Original child traversal, fallback precedence, cartridge division and GCD run
unchanged. Typed block getters, copy/clear, resource and bounded string/allocator
services are supplied. This is not raw-BLK parser certification.
"""
import hashlib,struct
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from native_oracle import Oracle
RANGES={0x1414a9450:0x1414aa7ce,0x1410abe00:0x1410ac538}
SERVICE={0x14021b670:'hash',0x1400ed210:'name',0x1430a9b20:'name',0x1430a5290:'string_get',0x1430a75e0:'bool_get',0x1430a5b00:'int_get',0x1430a3e70:'empty',0x1430a47e0:'empty',0x1430a4350:'copy_block',0x1430a48d0:'destroy_block',0x140ec7ab0:'asset',0x1402172c0:'reserve',0x146bebc20:'strlen',0x146bf1690:'strcmp',0x146c783f0:'memcpy',0x22001f100:'alloc',0x22001f110:'resize',0x22001f120:'realloc',0x22001f130:'free'}
class CmLoadoutGroupsOracle(Oracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary);self.hashes={};md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a,e in RANGES.items():
   code=self.pe.read(a,e-a);self.map(a,code);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest()
   for ins in md.disasm(code,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      p=ins.address+ins.size+op.mem.disp;n=max(16,op.size);self.map(p,self.pe.read(p,n) if self.pe.offset(p) is not None else bytes(n))
  self.map(self.base+0x20000,bytes(0x100000));self.m.hook_add(uc.UC_HOOK_CODE,self.service)
  for a in SERVICE:self.map(a,b'\xc3')
 def guard(self,m,a,size,_):
  if a in SERVICE or any(lo<=a<hi for lo,hi in RANGES.items()):return
  return super().guard(m,a,size,_)
 def alloc(self,n):
  if n<0 or n>100000:raise ValueError('Grouping allocator single-request bound')
  p=(self.cursor+15)&~15;self.cursor=p+max(n,16)
  if self.cursor>self.base+0x110000:raise ValueError('Grouping allocator total bound')
  self.m.mem_write(p,bytes(max(n,16)));return p
 def text(self,p):
  if not p:return ''
  data=bytearray()
  for n in range(4096):
   c=bytes(self.m.mem_read(p+n,1))[0]
   if not c:return data.decode('utf8')
   data.append(c)
  raise ValueError('Grouping string bound')
 def string(self,value):
  if value in self.strings:return self.strings[value]
  data=value.encode('utf8')+b'\0';p=self.alloc(len(data));self.m.mem_write(p,data);self.strings[value]=p;return p
 def block(self,config,name='',ordered_children=None):
  p=self.alloc(48);self.blocks[p]=config;params=[];children=[]
  for key,value in config.items():
   if key not in self.names:self.names[key]=len(self.names)+1
   if isinstance(value,dict):children.append((key,value))
   elif isinstance(value,list) and value and isinstance(value[0],dict):children.extend((key,v) for v in value)
   else:params.append((key,value))
  if ordered_children is not None:
   if config:raise ValueError('Ordered children require an explicit parameter-free fixture block')
   children=list(ordered_children)
   for key,_ in children:
    if key not in self.names:self.names[key]=len(self.names)+1
  child_ptrs=[self.block(v,k) for k,v in children];records=bytearray()
  for key,value in params:
   if isinstance(value,bool):kind,payload=9,int(value)
   elif type(value)is int:kind,payload=2,value&0xffffffff
   elif isinstance(value,str):kind,payload=1,0
   else:raise ValueError('Unsupported grouping decoded type')
   records.extend(struct.pack('<II',(kind<<24)|self.names[key],payload))
  data=records+b''.join(struct.pack('<Q',v) for v in child_ptrs);array=self.alloc(len(data));self.m.mem_write(array,bytes(data) or bytes(8));descriptor=self.alloc(16);self.write(descriptor,'<QI',array,len(data));self.write(p,'<QIHHiiQ',self.shared,self.names[name]+1 if name else 0,len(params),len(children),-1,-1,descriptor);self.write(p+32,'<I',2);return p
 def publish_names(self):
  count=len(self.names)+1;entries=self.alloc(count*8);data=bytearray(b'\0')
  for name,index in self.names.items():self.write(entries+index*8,'<I',len(data));data.extend(name.encode()+b'\0')
  if len(data)>=4096:raise ValueError('Grouping supplied name-page bound')
  page=self.alloc(len(data));self.m.mem_write(page,bytes(data));self.write(self.shared+0x18,'<Q',entries);self.write(self.shared+0x20,'<I',count);self.write(self.shared+0x28,'<Q',page);self.write(self.shared+0x40,'<I',0);self.write(self.shared+0x4a,'<B',12);self.write(self.shared+0x68,'<B',8)
 def service(self,m,a,size,_):
  if a not in SERVICE:return
  kind=SERVICE[a];rcx,rdx,r8,r9=(m.reg_read(r) for r in (x.UC_X86_REG_RCX,x.UC_X86_REG_RDX,x.UC_X86_REG_R8,x.UC_X86_REG_R9));answer=0
  if kind=='hash':answer=0
  elif kind=='name':answer=self.names.get(self.text(rdx),0xffffffff)
  elif kind in ('string_get','bool_get','int_get'):
   if rcx not in self.blocks:raise ValueError('Unknown grouping block service')
   key=self.text(rdx);self.reads.add(key);config=self.blocks[rcx]
   if kind=='string_get':
    value=config.get(key,None);answer=struct.unpack('<Q',m.mem_read(r8,8))[0] if value is None else self.string(value)
   elif kind=='bool_get':
    value=config.get(key,None);answer=bytes(m.mem_read(r8,1))[0] if value is None else int(value)
   else:
    value=config.get(key,None);answer=(struct.unpack('<i',m.mem_read(r8,4))[0] if value is None else value)&0xffffffff
  elif kind=='empty':
   p=self.block({});m.mem_write(rcx,bytes(m.mem_read(p,32)));self.blocks[rcx]={};answer=rcx
  elif kind=='copy_block':
   if rdx not in self.blocks:raise ValueError('Unknown grouping copy source')
   m.mem_write(rcx,bytes(m.mem_read(rdx,32)));self.blocks[rcx]=self.blocks[rdx];answer=rcx
  elif kind=='destroy_block':pass
  elif kind=='asset':
   name=self.text(rdx)
   if (r8&255)!=self.policy:raise ValueError('Weapon load policy')
   self.write(rcx,'<Q',self.assets.get(name,0))
  elif kind=='strlen':answer=len(self.text(rcx).encode())
  elif kind=='strcmp':
   left=self.text(rcx).encode()+b'\0';right=self.text(rdx).encode()+b'\0';answer=0
   for l,r in zip(left,right):
    if l!=r:answer=(l-r)&0xffffffff;break
  elif kind=='memcpy':
   if r8>100000:raise ValueError('Grouping copy bound')
   if r8:m.mem_write(rcx,bytes(m.mem_read(rdx,r8)))
   answer=rcx
  elif kind=='alloc':answer=self.alloc(rdx)
  elif kind=='resize':answer=0
  elif kind=='realloc':raise ValueError('Unexpected grouping realloc domain')
  elif kind=='free':pass
  elif kind=='reserve':
   old,allocator,count,capacity=struct.unpack('<QQII',m.mem_read(rcx,24));new=self.alloc(rdx*8)
   if count:m.mem_write(new,bytes(m.mem_read(old,count*8)))
   self.write(rcx,'<QQII',new,allocator,count,rdx)
  m.reg_write(x.UC_X86_REG_RAX,answer);sp=m.reg_read(x.UC_X86_REG_RSP);m.reg_write(x.UC_X86_REG_RIP,struct.unpack('<Q',m.mem_read(sp,8))[0]);m.reg_write(x.UC_X86_REG_RSP,sp+8)
 def evaluate(self,vehicle,global_modifications,weapon_collection,definitions,world_flags=0):
  self.m.mem_write(self.base+0x20000,bytes(0x100000));self.cursor=self.base+0x30000;self.blocks={};self.names={};self.strings={};self.reads=set();self.shared=self.alloc(128)
  vehicle_block=self.block(vehicle);global_block=self.block({'modifications':global_modifications});weapons=self.block({},ordered_children=weapon_collection) if isinstance(weapon_collection,list) else self.block(weapon_collection);self.assets={name:self.block(data) for name,data in definitions.items()};self.publish_names()
  self.blocks[0x148038c38]={};empty=self.block({});self.map(0x148038c38,bytes(self.m.mem_read(empty,32)))
  allocator=self.base+0x20000;vt=self.base+0x21000;self.write(allocator,'<Q',vt)
  for offset,address in ((0x18,0x22001f100),(0x30,0x22001f110),(0x38,0x22001f120),(0x40,0x22001f130)):self.write(vt+offset,'<Q',address)
  self.map(0x148036110,struct.pack('<Q',allocator));self.map(0x148036118,struct.pack('<Q',allocator));self.map(0x147b87c10,struct.pack('<Q',self.base+0x22000));self.write(self.base+0x220d0,'<Q',global_block)
  self.map(0x147bc86ed,bytes([world_flags&1]));self.map(0x147bc0780,struct.pack('<Q',self.base+0x24000 if world_flags&2 else 0));self.write(self.base+0x26500,'<B',(world_flags>>2)&1);self.map(0x147bbded0,bytes(8));self.policy=((world_flags>>2)&1)^1 if not(world_flags&1) and world_flags&2 else 1
  result=self.base+0x28000;self.write(result,'<QQII',0,allocator,0,0);self.m.mem_write(self.sp,bytes(256));self.write(self.sp,'<Q',self.stop)
  for r,v in ((x.UC_X86_REG_RCX,vehicle_block),(x.UC_X86_REG_RDX,weapons),(x.UC_X86_REG_R8,result),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(r,v)
  self.m.emu_start(0x1414a9450,self.stop,count=500000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Grouping instruction budget')
  array,allocator,count,capacity=struct.unpack('<QQII',self.m.mem_read(result,24))
  if count>256:raise ValueError('Grouping output-row bound')
  rows=[]
  for j in range(count):name,cartridges,gcd,ratio=struct.unpack('<Qiii',self.m.mem_read(array+j*24,20));rows.append({'modification':self.text(name) if name else None,'cartridges':cartridges,'common_divisor':gcd,'ratio':ratio})
  return rows
