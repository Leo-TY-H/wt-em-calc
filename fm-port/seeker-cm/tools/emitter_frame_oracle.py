import hashlib,struct
import capstone as cs
from unicorn import x86_const as x
from native_oracle import Oracle
RANGES={0x1414afc05:0x1414afc73,0x1414b0216:0x1414b0465,0x1414b047d:0x1414b0491,0x1414aff73:0x1414affaf}
class EmitterFrameOracle(Oracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary);self.hashes={};md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a,e in RANGES.items():
   code=self.pe.read(a,e-a);self.map(a,code);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest()
   for ins in md.disasm(code,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      addr=ins.address+ins.size+op.mem.disp;n=max(16,op.size);self.map(addr,self.pe.read(addr,n))
 def guard(self,m,address,size,_):
  if any(a<=address<e for a,e in RANGES.items()):return
  return super().guard(m,address,size,_)
 def execute(self,a,e):
  self.m.emu_start(a,e,count=2000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=e:raise ValueError('Emitter frame instruction budget')
 def evaluate_frame(self,f):
  sp=self.base+0x18000;matrix=self.base+0x8000;self.m.mem_write(sp,bytes(0x800));self.m.mem_write(matrix,f[:64]);self.m.mem_write(sp+0x548,f[64:76])
  for reg,v in ((x.UC_X86_REG_RSP,sp),(x.UC_X86_REG_XMM13,0),(x.UC_X86_REG_XMM6,0),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(reg,v)
  self.execute(0x1414afc05,0x1414afc73)
  if struct.unpack_from('<I',f,76)[0]:
   self.m.reg_write(x.UC_X86_REG_RSI,matrix);self.m.reg_write(x.UC_X86_REG_R15,0)
   self.execute(0x1414b0216,0x1414b0465);self.m.reg_write(x.UC_X86_REG_RAX,0)
   self.execute(0x1414b047d,0x1414affaf)
  else:self.execute(0x1414aff73,0x1414affaf)
  return bytes(self.m.mem_read(sp+0x490,48))
