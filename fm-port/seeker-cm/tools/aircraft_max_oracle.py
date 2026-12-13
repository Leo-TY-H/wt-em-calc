"""Execute current maximum-signature instructions using shared FM fixtures."""
import hashlib,struct
import capstone as cs
from unicorn import x86_const as x
from aircraft_oracle import AircraftOracle
class AircraftMaxOracle(AircraftOracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary);self.maximum_start=0x14411c0a0;self.maximum_end=self.pe.function(self.maximum_start)[1]
  code=self.pe.read(self.maximum_start,self.maximum_end-self.maximum_start);self.map(self.maximum_start,code);self.hashes[hex(self.maximum_start)]=hashlib.sha256(code).hexdigest()
  self.map(0x14734f340,self.pe.read(0x14734f340,24))
  md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for ins in md.disasm(code,self.maximum_start):
   for op in ins.operands:
    if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
     addr=ins.address+ins.size+op.mem.disp;n=max(op.size,16);self.map(addr,self.pe.read(addr,n) if self.pe.offset(addr) is not None else bytes(n))
 def guard(self,m,address,size,_):
  if 0x14411c0a0<=address<0x14411c5e0:return
  return super().guard(m,address,size,_)
 def evaluate_maximum(self,f):
  super().evaluate_aircraft(f)
  word=lambda n:struct.unpack_from('<I',f,n)[0]
  fm,query,estate=(self.base+n for n in (0x23000,0x2e000,0x2f100))
  self.entry(0x14411c0a0,((x.UC_X86_REG_RCX,query+12),(x.UC_X86_REG_RDX,fm),(x.UC_X86_REG_R8,query+36),(x.UC_X86_REG_R9,estate)),[(0x28,'<I',word(0)),(0x30,'<I',word(4)),(0x38,'<I',word(8))])
  return bytes(4)+struct.pack('<I',self.m.reg_read(x.UC_X86_REG_XMM0)&0xffffffff)
