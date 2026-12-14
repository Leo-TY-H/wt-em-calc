"""Unmodified current141466ba0..141466cfe count allocation instruction slice."""
import hashlib,struct
import unicorn as uc
from unicorn import x86_const as x
from native_oracle import Oracle
START,END=0x141466ba0,0x141466cfe
class CmLoadoutCountOracle(Oracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary);code=self.pe.read(START,END-START)
  self.map(START,code);self.hashes={hex(START):hashlib.sha256(code).hexdigest()}
  self.map(self.base+0x20000,bytes(0x5000));self.map(0x147bbe898,struct.pack('<Q',self.base+0x24000))
 def guard(self,m,a,size,_):
  if START<=a<END:return
  return super().guard(m,a,size,_)
 def evaluate(self,f):
  if len(f)!=36:raise ValueError('Count wire size')
  remaining,requested,cartridge,replicas,initial,count=struct.unpack_from('<4i2I',f)
  later,p1a,p1b,owner1542,present,flags,world,enabled=f[24:32];mode=struct.unpack_from('<i',f,32)[0]
  group=self.base+0x20000;params=group+0x100;controller=group+0x200;gun=group+0x600;owner=group+0x1000;aux=group+0x3000
  self.m.mem_write(group,bytes(0x5000));self.write(group+0x80,'<II',initial,count);self.write(params+0x1a,'<BB',p1a,p1b)
  self.write(controller+0x248,'<Q',owner);self.write(owner+0x1542,'<B',owner1542);self.write(owner+0xf98,'<Q',aux if present else 0)
  self.write(aux+0x1d8,'<B',flags);self.write(aux+0x780,'<i',mode);self.write(self.base+0x240f3,'<B',world);self.write(gun+0x4d8,'<B',enabled)
  self.m.mem_write(self.sp,bytes(0x900))
  for offset,fmt,value in [(0x50,'Q',controller),(0x68,'Q',gun),(0x70,'i',requested),(0x78,'Q',params),(0x90,'B',later),(0x148,'i',cartridge),(0x208,'I',1),(0x648,'Q',0),(0x818,'Q',0),(0x828,'i',replicas)]:self.write(self.sp+offset,'<'+fmt,value)
  for reg,value in ((x.UC_X86_REG_RBX,group),(x.UC_X86_REG_ESI,remaining&0xffffffff),(x.UC_X86_REG_RSP,self.sp)):self.m.reg_write(reg,value)
  try:self.m.emu_start(START,END,count=300)
  except uc.UcError as exc:
   if exc.errno!=uc.UC_ERR_EXCEPTION:raise
   return struct.pack('<IiII',2,remaining,initial,count)
  rip=self.m.reg_read(x.UC_X86_REG_RIP)
  if rip!=END:
   # Unicorn 2.1 stops on the faulting IDIV without raising. Accept that stop only at one of the
   # slice's three IDIVs and only when its operands really fault (zero divisor or INT_MIN/-1).
   divisor={0x141466bf3:cartridge,0x141466c13:replicas,0x141466c25:cartridge}.get(rip)
   dividend=struct.unpack('<q',struct.pack('<II',self.m.reg_read(x.UC_X86_REG_EAX),self.m.reg_read(x.UC_X86_REG_EDX)))[0]
   if divisor is None or not(divisor==0 or (divisor==-1 and dividend==-0x80000000)):raise ValueError('Count instruction ceiling')
   return struct.pack('<IiII',2,remaining,initial,count)
  return struct.pack('<II',0,self.m.reg_read(x.UC_X86_REG_ESI))+bytes(self.m.mem_read(group+0x80,8))
