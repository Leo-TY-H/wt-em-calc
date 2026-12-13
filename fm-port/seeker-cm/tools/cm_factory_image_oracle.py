"""Current factory fresh allocation through its first property-bind boundary.

Original base/reset/helper constructors run completely. Bounded allocator,
memset and the property-bind boundary are supplied, observable services.
"""
import hashlib,struct
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from native_oracle import Oracle
class CmFactoryImageOracle(Oracle):
 def __init__(self,repo,binary):
  self.services={0x22001f100:1,0x146c07c2c:2,0x146c78a90:3,0x1414174a0:4,0x146c783f0:5,0x141ba90f0:6};self.ranges=[];super().__init__(repo,binary);self.hashes={};md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  self.bind_return=None
  for start in (0x141439a30,0x14141d8e0,0x14141de80,0x141c67480,0x141c67540,0x1414174a0):
   a,e=self.pe.function(start);self.ranges.append((a,e));code=self.pe.read(a,e-a);self.map(a,code);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest()
   for ins in md.disasm(code,a):
    if start==0x141439a30 and ins.mnemonic=='call' and ins.op_str=='0x1414174a0':self.bind_return=ins.address+ins.size
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      p=ins.address+ins.size+op.mem.disp;n=max(op.size,16);self.map(p,self.pe.read(p,n) if self.pe.offset(p) is not None else bytes(n))
  self.map(self.base+0x20000,bytes(0x50000));self.m.hook_add(uc.UC_HOOK_CODE,self.service)
  for a in self.services:
   if a!=0x1414174a0:self.map(a,b'\xc3')
  if self.bind_return is None:raise ValueError('Factory bind call not located')
  self.m.hook_add(uc.UC_HOOK_CODE,self.after_bind,begin=self.bind_return,end=self.bind_return)
 def after_bind(self,m,a,size,_):
  if self.include_bind:
   if not(m.reg_read(x.UC_X86_REG_RAX)&255):raise ValueError('Original successful property bind failed')
   m.reg_write(x.UC_X86_REG_RIP,self.stop)
 def guard(self,m,a,size,_):
  if a in self.services or any(lo<=a<hi for lo,hi in self.ranges):return
  return super().guard(m,a,size,_)
 def service(self,m,a,size,_):
  if a not in self.services:return
  kind=self.services[a]
  if kind==1:
   if m.reg_read(x.UC_X86_REG_RDX)!=0x808:raise ValueError('Rocket allocation size')
   m.reg_write(x.UC_X86_REG_RAX,self.body);self.allocations.append(0x808)
  elif kind==2:
   n=m.reg_read(x.UC_X86_REG_RCX);expected=(0x18,0x58)[self.helper_allocations]
   if n!=expected:raise ValueError('Rocket helper allocation order')
   address=self.helpers[self.helper_allocations];self.helper_allocations+=1;self.allocations.append(n);m.reg_write(x.UC_X86_REG_RAX,address)
  elif kind==3:
   address=m.reg_read(x.UC_X86_REG_RCX);n=m.reg_read(x.UC_X86_REG_R8)
   if address!=self.body or n!=0x808 or m.reg_read(x.UC_X86_REG_RDX)!=0:raise ValueError('Rocket zero initializer')
   m.mem_write(address,bytes(n));m.reg_write(x.UC_X86_REG_RAX,address)
  elif kind==4:
   if m.reg_read(x.UC_X86_REG_RCX)!=self.body:raise ValueError('Factory bind object')
   self.property=m.reg_read(x.UC_X86_REG_RDX)&0xffffffff
   if self.include_bind:return
   m.reg_write(x.UC_X86_REG_RAX,0)
  elif kind==5:
   n=m.reg_read(x.UC_X86_REG_R8)
   if n:raise ValueError('Unexpected nonempty geometry rows')
   m.reg_write(x.UC_X86_REG_RAX,m.reg_read(x.UC_X86_REG_RCX))
  else:
   if m.reg_read(x.UC_X86_REG_RCX)!=self.helpers[1] or m.reg_read(x.UC_X86_REG_RDX)!=self.base+0x588b8 or (m.reg_read(x.UC_X86_REG_XMM2)&0xffffffff)!=0x43960000:raise ValueError('Effect property binding ABI')
  sp=m.reg_read(x.UC_X86_REG_RSP);m.reg_write(x.UC_X86_REG_RIP,struct.unpack('<Q',m.mem_read(sp,8))[0]);m.reg_write(x.UC_X86_REG_RSP,sp+8)
 def evaluate(self,f):
  if len(f)!=96:raise ValueError('Fresh factory wire')
  keys=struct.unpack_from('<5Q',f);self.body,allocator_a,allocator_b=keys[:3];self.helpers=keys[3:];self.helper_allocations=0;self.allocations=[];self.property=None;self.include_bind=bool(f[57])
  if (self.body,*self.helpers)!=(self.base+0x20000,self.base+0x23000,self.base+0x24000) or allocator_b!=self.base+0x50000:raise ValueError('Bounded address fixture')
  self.m.mem_write(self.base+0x20000,bytes(0x50000));self.m.mem_write(self.helpers[0],bytes([f[56]])*0x18);self.m.mem_write(self.helpers[1],bytes([f[56]])*0x58)
  self.write(allocator_b,'<Q',self.base+0x51000);self.write(self.base+0x51018,'<Q',0x22001f100);self.map(0x148036100,struct.pack('<Q',allocator_a));self.map(0x148036110,struct.pack('<Q',allocator_b));self.map(0x147b8ed50,f[40:44]);self.map(0x147b202b8,f[44:48]);self.map(0x147b23d00,f[48:52]);self.map(0x147b23cfc,f[52:56])
  self.map(0x14803758c,struct.pack('<I',0));self.map(0x148037590,struct.pack('<Q',self.base+0x52000));self.map(0x148037598,struct.pack('<Q',self.base+0x53000))
  props=self.base+0x58000;geometry=self.base+0x5a000
  self.write(props+0xc,'<I',2);self.write(props+0x110,'<f',300.);self.m.mem_write(props+0x2a0,f[60:64]);self.write(props+0x9f0,'<I',0xffffffff);self.write(props+0x670,'<I',1);self.write(props+0x678,'<f',1. if f[58] else 0.)
  start=struct.unpack_from('<f',f,64)[0]
  for j in range(26):self.write(geometry+j*4,'<f',start+j*.125)
  self.map(0x147bac950,bytes(0x68));self.write(0x147bac950,'<Q',self.base+0x5c000);self.write(0x147bac9b0,'<I',2);self.write(self.base+0x5c008,'<Q',props)
  self.map(0x147ba33c0,bytes(0x68));self.write(0x147ba33c0,'<Q',self.base+0x5d000);self.write(self.base+0x5d010,'<Q',geometry)
  self.map(0x147bbd4e8,bytes(0x68))
  wrapper=self.base+0x54000;record=self.base+0x55000;self.write(wrapper+0x10,'<B',1);self.write(record+0xf0,'<I',1);self.m.mem_write(self.sp,bytes(256));self.write(self.sp,'<Q',self.stop);self.write(self.sp+0x28,'<Q',self.base+0x56000)
  for r,v in ((x.UC_X86_REG_RCX,wrapper),(x.UC_X86_REG_RDX,record),(x.UC_X86_REG_R8,0),(x.UC_X86_REG_R9,0),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(r,v)
  self.m.emu_start(0x141439a30,self.stop,count=30000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop or self.allocations!=[0x808,0x18,0x58] or self.property is None:raise ValueError('Fresh constructor boundary/order')
  return bytes(self.m.mem_read(self.body,0x808))+bytes(self.m.mem_read(self.helpers[0],0x18))+bytes(self.m.mem_read(self.helpers[1],0x58))+bytes(self.m.mem_read(0x147b202b8,4))+struct.pack('<I',self.property)
