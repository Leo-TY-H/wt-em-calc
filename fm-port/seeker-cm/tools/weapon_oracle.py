"""Current weapon count, delay, sequence and group-consumption instructions.

The full delay function executes; owner reload, optional simulation-step getter,
entity modifier and damage predicates are supplied services with recorded order.
"""
import hashlib,struct
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from native_oracle import Oracle
RANGES={0x1413de530:0x1413de677,0x1413df120:0x1413df3d2,0x1413e7ba0:0x1413eb68c,0x140e42db0:0x140e4823b}
SERVICES={0x14144d6d0:0,0x22001f200:1,0x22001f210:2,0x1403b93b0:3,0x22001f230:4}
class WeaponOracle(Oracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary);self.map(self.base+0x20000,bytes(0x20000));self.hashes={}
  md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a,e in RANGES.items():
   code=self.pe.read(a,e-a);self.map(a,code);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest()
   for ins in md.disasm(code,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      addr=ins.address+ins.size+op.mem.disp;n=max(16,op.size)
      self.map(addr,self.pe.read(addr,n) if self.pe.offset(addr) is not None else bytes(n))
  for a in SERVICES:self.map(a,b'\xc3');self.m.hook_add(uc.UC_HOOK_CODE,self.service,begin=a,end=a)
 def guard(self,m,address,size,_):
  if address in SERVICES or any(a<=address<e for a,e in RANGES.items()):return
  return super().guard(m,address,size,_)
 def service(self,m,address,size,_):
  kind=SERVICES[address]
  if kind==0:m.reg_write(x.UC_X86_REG_RAX,int(bool(self.u(0))))
  elif kind==4:
   sp=m.reg_read(x.UC_X86_REG_RSP);seed_ptr=struct.unpack('<Q',m.mem_read(sp+0x50,8))[0]
   self.step_rows.append((struct.unpack('<I',m.mem_read(seed_ptr,4))[0],m.reg_read(x.UC_X86_REG_XMM0)&0xffffffff,m.mem_read(sp+0x40,1)[0]))
   # Deliberately consume/alter the local stream. The parent must overwrite it
   # for the next weapon, rather than inheriting this service's final value.
   self.write(seed_ptr,'<I',0xdeadbeef)
  else:
   self.events.append(kind)
   if kind==1:self.trace[0]=m.reg_read(x.UC_X86_REG_RDX)&0xffffffff;value=self.u(32)
   elif kind==2:value=self.u(36)
   else:
    self.trace[1:]=[m.reg_read(r)&0xffffffff for r in (x.UC_X86_REG_RCX,x.UC_X86_REG_RDX,x.UC_X86_REG_R8)];value=self.u(40)
   m.reg_write(x.UC_X86_REG_XMM0,value)
  sp=m.reg_read(x.UC_X86_REG_RSP);m.reg_write(x.UC_X86_REG_RIP,struct.unpack('<Q',m.mem_read(sp,8))[0]);m.reg_write(x.UC_X86_REG_RSP,sp+8)
 def evaluate_weapon(self,fixture):
  self.fixture=fixture;self.events=[];self.trace=[0]*4;self.step_rows=[]
  self.u=lambda n:struct.unpack_from('<I',fixture,4+n)[0]
  signed=lambda n:struct.unpack_from('<i',fixture,4+n)[0]
  kind=struct.unpack_from('<I',fixture)[0];gun,props,owner,optional=(self.base+n for n in (0x24000,0x25000,0x26000,0x2a000))
  self.m.mem_write(self.base+0x20000,bytes(0x20000));self.m.mem_write(self.sp,bytes(0x100));self.write(self.sp,'<Q',self.stop)
  self.write(gun+0x3d8,'<Q',props);self.write(gun+8,'<Q',owner)
  if kind==1:
   selected=self.u(68);group=props+0xb0+selected*0xa0;pattern=self.base+0x30000;ammo=self.base+0x31000
   self.write(gun,'<Q',0x146da8458 if self.u(64) else 0);self.write(gun+0x62c,'<B',selected)
   self.write(gun+0x4dc,'<I',self.u(8));self.write(gun+0x705,'<B',self.u(88));self.write(gun+0x1c,'<I',self.u(56));self.write(gun+0x24,'<I',self.u(104))
   self.write(props+0x90,'<I',self.u(16));self.write(props+0x48c,'<3I',self.u(20),self.u(24),self.u(28));self.write(props+0x4fc,'<B',self.u(80))
   self.write(group,'<I',self.u(76));self.write(group+0x88,'<H',self.u(72)&0xffff)
   if self.u(76)>=9:self.write(group+8,'<Q',pattern)
   else:pattern=group+8
   for j in range(max(1,self.u(76))):self.write(pattern+j*8,'<Q',ammo+j*64);self.write(ammo+j*64+0x2c,'<I',self.u(116+j*4))
   self.write(gun+8,'<Q',owner if self.u(44) else 0);self.write(owner+8,'<H',self.u(52)&0xffff);self.write(owner+0x94,'<I',self.u(48));self.write(owner+0x88,'<I',self.u(60))
   vt=self.base+0x2c000;self.write(owner,'<Q',vt);self.write(vt+0x4c8,'<Q',0x22001f200)
   tick=self.base+0x2b000;tickvt=self.base+0x2c800;self.write(owner+0xd10,'<Q',tick if self.u(84) else 0);self.write(tick,'<Q',tickvt);self.write(tickvt+0x140,'<Q',0x22001f210)
   slots=self.base+0x2d000;entries=self.base+0x2e000;self.write(owner+0x10c0,'<Q',slots if self.u(100) else 0);self.write(slots+0x1d8,'<I',self.u(108));self.write(slots+0x1c8,'<Q',entries)
   for j in range(self.u(108)):self.write(entries+j*0x3c0+0x15a,'<H',self.u(112)&0xffff)
   self.write(self.sp+0x28,'<B',self.u(92));self.m.reg_write(x.UC_X86_REG_XMM1,self.u(0));self.m.reg_write(x.UC_X86_REG_XMM2,self.u(4));self.m.reg_write(x.UC_X86_REG_R9,self.u(96));start,end=0x1413df120,self.stop
  elif kind==2:
   self.write(props+0x1a,'<BB',self.u(4),self.u(8));self.write(gun+0x2c0,'<H',self.u(32)&0xffff);self.write(props+0xa8,'<I',self.u(36));self.write(gun+0x62c,'<B',self.u(40))
   self.write(owner+0x90,'<II',self.u(12),self.u(16));self.write(owner+0x3258,'<I',self.u(20));self.write(owner+0xf98,'<Q',optional if self.u(24) else 0);self.write(optional+0x1d8,'<B',0x80 if self.u(28) else 0)
   for j in range(4):self.write(props+0x134+j*0xa0,'<I',self.u(48+j*4))
   self.m.reg_write(x.UC_X86_REG_RDX,self.u(44));start,end=0x1413de530,self.stop
  elif kind==3:
   self.write(gun+0x500,'<I',self.u(16));self.write(gun+0x650,'<I',self.u(20));self.write(props+0xa0,'<I',self.u(4));self.write(props+0x138,'<H',self.u(8)&0xffff);self.write(gun+0x528,'<B',self.u(12)&255)
   self.m.reg_write(x.UC_X86_REG_XMM10,self.u(0));self.m.reg_write(x.UC_X86_REG_RSI,gun);start,end=0x1413e80c8,0x1413e8118
  elif kind==4:
   group=props+0xb0;self.write(group+0x84,'<I',self.u(0));self.write(group+0x80,'<I',self.u(4));self.write(props+0x9c,'<I',self.u(8));self.write(group,'<I',self.u(12));self.write(group+0x94,'<I',self.u(16));self.write(group+0x98,'<B',self.u(20));self.write(props+0xa0,'<I',self.u(24));self.map(0x147c043d8,bytes([self.u(28)]))
   self.write(owner+0x90,'<II',self.u(32),self.u(36));self.write(owner+0x3258,'<I',self.u(40));self.write(owner+0xf98,'<Q',optional if self.u(44) else 0);self.write(optional+0x1d8,'<B',0x80 if self.u(48) else 0)
   self.m.reg_write(x.UC_X86_REG_RSI,gun);self.m.reg_write(x.UC_X86_REG_RDI,group);start,end=0x1413e82ad,0x1413e857e
  elif kind==5:
   fm=self.base+0x33000;container=self.base+0x2d000;array=self.base+0x2e000;vtable=self.base+0x30000
   self.write(owner+8,'<H',self.u(8)&0xffff);self.write(owner+0x1030,'<I',self.u(16));self.write(owner+0x10c0,'<Q',container)
   self.write(container+0x308,'<Q',array);self.write(container+0x318,'<I',self.u(12)+1);self.write(vtable+0x130,'<Q',0x22001f230);self.write(fm+0x4ea8,'<I',self.u(4))
   for j in range(self.u(12)+1):
    ptr=self.base+0x2f000+j*16;self.write(array+j*8,'<Q',ptr);self.write(ptr,'<Q',vtable)
   self.m.reg_write(x.UC_X86_REG_RAX,fm);self.m.reg_write(x.UC_X86_REG_R15,owner);self.m.reg_write(x.UC_X86_REG_XMM7,self.u(0));self.m.reg_write(x.UC_X86_REG_RBX,0)
   start,end=0x140e4803f,0x140e48188
  else:raise ValueError('Weapon fixture kind')
  for reg,v in ((x.UC_X86_REG_RCX,gun),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(reg,v)
  self.m.emu_start(start,end,count=20000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=end:raise ValueError('Weapon instruction budget')
  result=bytearray(64)
  if kind==1:
   code=0
   for event in self.events:code=(code<<4)|event
   struct.pack_into('<7I',result,0,self.m.reg_read(x.UC_X86_REG_XMM0)&0xffffffff,len(self.events),code,*self.trace)
  elif kind==2:struct.pack_into('<I',result,0,self.m.reg_read(x.UC_X86_REG_RAX)&0xffffffff)
  elif kind==3:
   result[:4]=self.m.mem_read(gun+0x500,4);result[4:8]=self.m.mem_read(gun+0x650,4)
   struct.pack_into('<Ii',result,8,struct.unpack('<H',self.m.mem_read(props+0x138,2))[0],struct.unpack('<b',self.m.mem_read(gun+0x528,1))[0])
  elif kind==4:struct.pack_into('<3I',result,0,struct.unpack('<I',self.m.mem_read(group+0x84,4))[0],self.m.mem_read(group+0x98,1)[0],self.m.reg_read(x.UC_X86_REG_RCX)&0xffffffff)
  else:
   if len(self.step_rows)!=self.u(12)+1:raise ValueError('Weapon iteration count')
   struct.pack_into('<3I',result,0,*self.step_rows[-1])
  return bytes(result)
