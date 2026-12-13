import hashlib
import capstone as cs
from unicorn import x86_const as x
from native_oracle import Oracle
RANGES={0x1434f00b0:0x1434f042b,0x14414c470:0x14414c5ed}
class FrameOracle(Oracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary);self.hashes={};md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a,e in RANGES.items():
   code=self.pe.read(a,e-a);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest();self.map(a,code)
   for ins in md.disasm(code,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      addr=ins.address+ins.size+op.mem.disp;n=max(op.size,16);self.map(addr,self.pe.read(addr,n) if self.pe.offset(addr) is not None else bytes(n))
 def guard(self,m,address,size,_):
  if any(a<=address<e for a,e in RANGES.items()):return
  return super().guard(m,address,size,_)
 def evaluate_frame(self,fixture):
  state,body=self.base+0x8000,self.base+0x9000
  self.m.mem_write(state,bytes(0x100));self.m.mem_write(body,bytes(0x100));self.m.mem_write(state+12,fixture[16:24]);self.m.mem_write(body,fixture[24:36]);self.m.mem_write(body+12,fixture[:16])
  self.m.mem_write(self.sp-0x500,bytes(0x600));self.write(self.sp,'<Q',self.stop)
  for reg,v in ((x.UC_X86_REG_RCX,state),(x.UC_X86_REG_RDX,self.base+0xa000),(x.UC_X86_REG_R8,body),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(reg,v)
  self.m.emu_start(0x14414c470,0x14414c5ed,count=10000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=0x14414c5ed:raise ValueError('Original prefix instruction budget')
  return bytes(self.m.mem_read(self.m.reg_read(x.UC_X86_REG_RSP)+0x158,48))
