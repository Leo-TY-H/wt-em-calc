"""Original IR parent with supplied seeker/controller results and argument trace."""
import hashlib,struct
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from native_oracle import Oracle
START,END=0x14402dc30,0x14402efeb
class IrManagerOracle(Oracle):
 def __init__(self,repo,binary):
  self.services={0x144151df0:1,0x14550c180:2,0x14550e570:3,0x14550f630:4}
  super().__init__(repo,binary);code=self.pe.read(START,END-START);self.map(START,code);self.hashes={hex(START):hashlib.sha256(code).hexdigest()}
  md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for ins in md.disasm(code,START):
   for op in ins.operands:
    if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
     p=ins.address+ins.size+op.mem.disp;n=max(16,op.size);self.map(p,self.pe.read(p,n) if self.pe.offset(p) is not None else bytes(n))
  self.map(0x14734c4f0,self.pe.read(0x14734c4f0,24))
  for a in self.services:self.map(a,b'\xc3')
  self.m.hook_add(uc.UC_HOOK_CODE,self.service)
 def guard(self,m,a,size,_):
  if a in self.services or START<=a<END:return
  return super().guard(m,a,size,_)
 def ptr(self,a):return struct.unpack('<Q',self.m.mem_read(a,8))[0]
 def trace(self,data):
  for v in data:self.digest=((self.digest^v)*1099511628211)&0xffffffffffffffff
 def service(self,m,a,size,_):
  if a not in self.services:return
  kind=self.services[a];self.trace(struct.pack('<I',kind));sp=m.reg_read(x.UC_X86_REG_RSP);r=lambda n:m.reg_read(getattr(x,'UC_X86_REG_'+n));f=self.fixture
  field=lambda offset,n:bytes(m.mem_read(self.ptr(sp+offset),n))
  scalar=lambda n:struct.pack('<I',r(n)&0xffffffff)
  if kind==1:
   self.seeker_ran=True
   state=r('RCX');raw=bytearray(m.mem_read(state,104));raw[:8]=f[940:948]
   designation=bytearray(m.mem_read(r('R9'),28));designation[1:4]=bytes(3)
   self.trace(bytes(raw)+field(0x28,44)+field(0x30,44)+scalar('R8')+bytes(designation)+bytes(m.mem_read(sp+0x38,1))+bytes(m.mem_read(sp+0x40,1))+bytes(m.mem_read(sp+0x48,4))+field(0x50,1))
   next=bytearray(f[1556:1660]);next[:8]=struct.pack('<Q',self.base+0x2000);m.mem_write(state,bytes(next))
   for offset,data in ((0x58,f[1780:1781]),(0x60,f[1660:1668]),(0x68,f[1668:1680]),(0x70,f[1692:1696]),(0x78,f[1708:1709]),(0x88,f[1696:1708]),(0x50,f[1784:1785])):m.mem_write(self.ptr(sp+offset),data)
   # The reports pointer is state+0x80 itself (lea r12,[rsi+0x80] at 14402e35e). The game's seeker
   # stores the count and that many 8-byte rows there and leaves the later rows as they were, so the
   # supplied seeker result does the same instead of writing all eight rows.
   reports=self.ptr(sp+0x80);rows=min(struct.unpack_from('<I',f,1712)[0],8);m.mem_write(reports,f[1712:1716]+f[1716:1716+8*rows])
  elif kind==2:
   self.trace(scalar('XMM1')+scalar('XMM2')+field(0x28,16)+bytes(m.mem_read(r('R9'),12))+field(0x30,8)+bytes(m.mem_read(sp+0x38,4))+bytes(m.mem_read(sp+0x40,4)))
   m.mem_write(self.ptr(sp+0x48),f[1804:1805]);m.mem_write(self.ptr(sp+0x50),f[1796:1804]);m.mem_write(self.ptr(sp+0x58),f[1788:1796])
  elif kind==3:
   self.trace(scalar('XMM1')+scalar('XMM2')+scalar('XMM3')+field(0x28,12)+field(0x30,16)+field(0x38,12)+field(0x40,12)+field(0x58,16)+field(0x60,16)+field(0x68,12)+field(0x70,12)+field(0x78,12)+bytes(m.mem_read(sp+0x80,4)))
   m.mem_write(self.ptr(sp+0x88),f[1808:1816])
  else:
   self.trace(scalar('XMM1')+bytes(m.mem_read(r('R8'),12))+bytes(m.mem_read(r('R9'),12))+b''.join(bytes(m.mem_read(sp+o,4)) for o in (0x28,0x30,0x38)))
   m.mem_write(self.ptr(sp+0x40),f[1816:1832])
  m.reg_write(x.UC_X86_REG_RAX,0);m.reg_write(x.UC_X86_REG_RIP,self.ptr(sp));m.reg_write(x.UC_X86_REG_RSP,sp+8)
 def evaluate_manager(self,f):
  if len(f)!=1864:raise ValueError('Manager wire length')
  self.fixture=f;self.digest=14695981039346656037;self.seeker_ran=False;flight,optical,state,context,view,records=(self.base+n for n in (0x1000,0x2000,0x3000,0x4000,0x5000,0x6000))
  self.m.mem_write(flight,f[:532]);self.m.mem_write(optical,f[532:716]);self.m.mem_write(state,bytes(0x300));self.m.mem_write(state,f[716:1100]);self.write(state+0xc8,'<Q',flight);self.write(state+0xe0,'<Q',optical)
  self.m.mem_write(context,bytes(0x100));self.write(context+8,'<Q',self.base+0x7000);self.write(self.base+0x7000,'<Q',0);self.write(context+0x10,'<Q',view);self.write(view,'<QI',records,struct.unpack_from('<I',f,1232)[0]);self.m.mem_write(records,f[1236:1556])
  self.m.mem_write(context+0x4c,f[1100:1156]);self.m.mem_write(context+0x84,f[1156:1212]);self.m.mem_write(context+0x48,f[1212:1216]);self.m.mem_write(context+0xbc,f[1216:1217]);self.m.mem_write(context+0xc0,f[1224:1232]);self.m.mem_write(context+0x28,f[1832:1864])
  self.m.mem_write(self.sp,bytes(0x100));self.write(self.sp,'<Q',self.stop)
  for reg,value in ((x.UC_X86_REG_RCX,state),(x.UC_X86_REG_RDX,context),(x.UC_X86_REG_XMM2,struct.unpack_from('<I',f,1220)[0]),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(reg,value)
  self.m.emu_start(START,self.stop,count=200000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Manager original instruction budget')
  result=bytearray(self.m.mem_read(state,384));result[0xc8:0xd0]=f[916:924];result[0xe0:0xe8]=f[1556:1564] if self.seeker_ran else f[940:948]
  return bytes(result)+struct.pack('<QI',self.digest,0)
