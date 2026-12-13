"""Original current grid query and projectile eligibility; supplied registry snapshot."""
import hashlib,struct
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from native_oracle import Oracle
RANGES={0x1405fb4f0:0x1405fc390,0x1405fe590:0x1405fe788}
class IrWorldGridOracle(Oracle):
 def __init__(self,repo,binary):
  self.service_addresses={0x22001f100:1,0x22001f110:2,0x22001f120:3,0x140576ce0:4}
  super().__init__(repo,binary);self.hashes={};md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a,e in RANGES.items():
   code=self.pe.read(a,e-a);self.map(a,code);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest()
   for ins in md.disasm(code,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      p=ins.address+ins.size+op.mem.disp;n=max(16,op.size);self.map(p,self.pe.read(p,n) if self.pe.offset(p) is not None else bytes(n))
  self.map(self.base+0x20000,bytes(0x70000))
  for p in self.service_addresses:self.map(p,b'\xc3')
  self.m.hook_add(uc.UC_HOOK_CODE,self.service)
  self.map(0x147b8ed50,bytes(4));self.map(0x147b7c220,bytes(0x4018));self.map(0x147b80250,bytes(0x4018));self.map(0x147b9a290,bytes(0x1018))
  # Original __tls_index is an input to the Windows TLS array. Populate every
  # index in this bounded fixture, without replacing the TLS branch itself.
  self.write(self.base+0x7f058,'<Q',self.base+0x7e000)
  self.m.mem_write(self.base+0x7e000,struct.pack('<Q',self.base+0x7d000)*512)
  self.m.reg_write(x.UC_X86_REG_GS_BASE,self.base+0x7f000)
  self.map(0x147bbe898,struct.pack('<Q',self.base+0x7c000))
  self.write(self.base+0x7c360,'<I',0);self.write(self.base+0x7c660,'<Q',0)
  self.write(self.base+0x7b110,'<2f',300.,5.)
  for offset,address in ((0x1b0,0x22001f100),(0x1c0,0x22001f110),(0x120,0x22001f120)):
   self.write(self.base+0x7a000+offset,'<Q',address)
 def guard(self,m,a,size,_):
  if a in self.service_addresses or any(lo<=a<hi for lo,hi in RANGES.items()):return
  return super().guard(m,a,size,_)
 def service(self,m,a,size,_):
  if a not in self.service_addresses:return
  kind=self.service_addresses[a]
  if kind==1:m.reg_write(x.UC_X86_REG_RAX,self.base+0x7b000)
  elif kind==2:m.reg_write(x.UC_X86_REG_RAX,0)
  elif kind==3:m.reg_write(x.UC_X86_REG_XMM0,0x3f800000)
  else:m.reg_write(x.UC_X86_REG_RAX,1)
  sp=m.reg_read(x.UC_X86_REG_RSP);ret=struct.unpack('<Q',m.mem_read(sp,8))[0];m.reg_write(x.UC_X86_REG_RSP,sp+8);m.reg_write(x.UC_X86_REG_RIP,ret)
 def evaluate_grid(self,f):
  if len(f)!=672:raise ValueError('Grid wire length')
  word=lambda o:struct.unpack_from('<I',f,o)[0]
  if word(92)>12 or word(64)>4:raise ValueError('Fixture bound')
  identities={};objects={};chain=[{} for _ in range(3)];maximum=[0.,0.,0.]
  for i in range(word(92)):
   at=96+i*48;g=word(at+20);dim=16 if g==2 else 32;p=self.base+0x20000+i*0x2000
   if g>2:raise ValueError('Grid kind')
   self.m.mem_write(p,bytes(0x2000));self.write(p,'<Q',self.base+0x7a000);source=p+(0x470 if g==2 else 0x1660)
   identity=word(at+16);identities[source]=identity;objects[identity]=source
   if g==2:
    self.write(p+0x4c,'<I',word(at+24));self.write(p+0x149,'<2B',1,1)
    radius=struct.unpack_from('<f',f,at+12)[0];self.write(p+0x150,'<f',radius*2);self.write(p+0x180,'<f',radius*2);self.write(p+0x374,'<f',radius)
   else:
    self.write(p+8,'<H',identity&0xffff);self.write(p+0x88,'<I',word(at+28));self.write(p+0x8c,'<H',word(at+24)&0xffff)
    self.write(p+0x90,'<2I',word(at+32),word(at+36));self.write(p+0xf90,'<H',word(at+40)&0xffff);self.write(p+0x1010,'<B',word(at+44)&255);self.write(p+0x1688,'<Q',p)
    radius=struct.unpack_from('<f',f,at+12)[0];self.write(p+0x21c,'<f',radius*radius)
   import math
   xyz=struct.unpack_from('<3f',f,at);coarse=lambda v:((math.floor(v)&0xffffffff)>>11)&(dim-1)
   cell=coarse(xyz[2])*dim+coarse(xyz[0]);chain[g].setdefault(cell,[]).append(i+1);maximum[g]=max(maximum[g],radius)
   self.m.mem_write(self.base+0x50000+g*0x1000+(i+1)*32,f[at:at+16]+struct.pack('<Qii',p,-(i+1),-(i+1)))
  for g,grid in enumerate((0x147b7c220,0x147b80250,0x147b9a290)):
   dim=16 if g==2 else 32;pool=self.base+0x50000+g*0x1000;holder=self.base+0x54000+g*8
   self.m.mem_write(grid,bytes(0x18+dim*dim*16));self.write(grid,'<QIff',11,dim-1,(dim-1)*2048.,maximum[g]);self.write(holder,'<Q',pool)
   for cell,indices in chain[g].items():
    address=grid+0x18+cell*16;self.write(address,'<qii',holder-address,indices[0],indices[-1])
    for n,index in enumerate(indices):
     previous=indices[n-1] if n else 0;following=indices[n+1] if n+1<len(indices) else 0
     self.write(pool+index*32+24,'<ii',following-index,previous-index)
  query=self.base+0x55000;vector=self.base+0x56000;entries=self.base+0x57000
  self.m.mem_write(query,bytes(128));self.m.mem_write(query,f[:40]);self.m.mem_write(query+64,f[48:52]+f[52:55]+b'\0'+f[60:64]+f[55:56]+f[56:57]+bytes(2))
  self.m.mem_write(entries,bytes(128));self.write(vector,'<QII',entries,word(64),16)
  for i in range(word(64)):
   identity=word(68+i*4)
   if identity not in objects:raise ValueError('Prefix source absent')
   self.write(entries+i*8,'<Q',objects[identity])
  self.map(0x147bc8514,f[84:88]);self.map(0x14805f06c,f[88:92]);self.m.mem_write(self.sp,bytes(0x100));self.write(self.sp,'<Q',self.stop)
  for offset,data in ((0x28,f[28:32]),(0x30,f[32:36]),(0x38,f[36:40]),(0x40,f[40:44]),(0x48,f[44:48])):self.m.mem_write(self.sp+offset,data)
  self.write(self.sp+0x50,'<Q',query+64);self.write(self.sp+0x58,'<Q',vector)
  for reg,value in ((x.UC_X86_REG_RCX,0),(x.UC_X86_REG_RDX,query),(x.UC_X86_REG_R8,query+12),(x.UC_X86_REG_XMM3,word(24)),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(reg,value)
  self.m.emu_start(0x1405fb4f0,self.stop,count=300000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Grid original instruction budget')
  count=struct.unpack('<I',self.m.mem_read(vector+8,4))[0]
  if count>16:raise ValueError('Output fixture capacity')
  result=[identities[struct.unpack('<Q',self.m.mem_read(entries+i*8,8))[0]] for i in range(count)]
  return struct.pack('<18I',0,count,*result,*([0]*(16-count)))
