import hashlib,struct
import capstone as cs
from unicorn import x86_const as x
from finite_oracle import FiniteOracle
START,END=0x1414273b6,0x141427521
class CloudOracle(FiniteOracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary);code=self.pe.read(START,END-START);self.hashes[hex(START)]=hashlib.sha256(code).hexdigest();self.map(START,code);md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for ins in md.disasm(code,START):
   for op in ins.operands:
    if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
     a=ins.address+ins.size+op.mem.disp;n=max(op.size,16);self.map(a,self.pe.read(a,n) if self.pe.offset(a) is not None else bytes(n))
 def guard(self,m,address,size,_):
  if START<=address<END:return
  return super().guard(m,address,size,_)
 def evaluate_cloud(self,f):
  obj,asset=self.base+0x8000,self.base+0x9000;self.fused=bool(struct.unpack_from('<I',f,56)[0]);self.m.mem_write(obj,bytes(0x400));self.m.mem_write(asset,bytes(0x600));self.m.mem_write(obj+0x374,f[:4]);self.m.mem_write(obj+0x248,f[4:8]);self.m.mem_write(obj+0x260,f[8:20]);self.m.mem_write(asset+0x5f4,f[52:53]);self.m.mem_write(asset+0x5f8,f[40:44])
  for off,a in ((24,0x147b27868),(28,0x147b2786c),(32,0x147b27870),(36,0x147b27874),(44,0x147b23d00),(48,0x147b23cfc)):self.map(a,f[off:off+4])
  before=bytes(self.m.mem_read(obj,0x400))
  for reg,v in ((x.UC_X86_REG_RBX,obj),(x.UC_X86_REG_R14,asset),(x.UC_X86_REG_XMM10,struct.unpack_from('<I',f,20)[0]),(x.UC_X86_REG_RSP,self.sp-8),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(reg,v)
  self.m.emu_start(START,END,count=50000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=END:raise ValueError('Original slice instruction budget')
  after=bytes(self.m.mem_read(obj,0x400))
  if before[:0x374]!=after[:0x374] or before[0x378:]!=after[0x378:]:raise ValueError('Original radius slice changed unrelated fields')
  return after[0x374:0x378]
