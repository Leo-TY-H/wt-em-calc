"""Original designation row selection/producer and INS designation leaf."""
import hashlib,struct
import capstone as cs
from unicorn import x86_const as x
from native_oracle import Oracle
RANGES={0x143666960:0x143666d1d,0x143666d20:0x143666e81,0x14550b1f0:0x14550b4e4}
class IrWorldDesignationOracle(Oracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary);self.hashes={};md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a,e in RANGES.items():
   code=self.pe.read(a,e-a);self.map(a,code);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest()
   for ins in md.disasm(code,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      p=ins.address+ins.size+op.mem.disp;n=max(16,op.size);self.map(p,self.pe.read(p,n) if self.pe.offset(p) is not None else bytes(n))
 def guard(self,m,a,size,_):
  if any(lo<=a<hi for lo,hi in RANGES.items()):return
  return super().guard(m,a,size,_)
 def setup(self):
  self.m.mem_write(self.sp,bytes(0x180));self.write(self.sp,'<Q',self.stop);self.m.reg_write(x.UC_X86_REG_RSP,self.sp);self.m.reg_write(x.UC_X86_REG_MXCSR,0x1f80)
 def run(self,entry):
  self.m.emu_start(entry,self.stop,count=100000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Designation instruction budget')
 def evaluate_designation(self,f):
  if len(f)!=616:raise ValueError('Designation wire size')
  word=lambda o:struct.unpack_from('<I',f,o)[0]
  body,records,view,aim,state,request=(self.base+n for n in (0x1000,0x2000,0x3000,0x4000,0x5000,0x6000))
  self.m.mem_write(body,f[:56]);self.m.mem_write(records,f[56:376]);self.write(view,'<QQ',records,word(376));self.m.mem_write(aim,f[392:484]);self.map(0x147b24688,f[388:392]);self.write(state,'<Q',0);self.m.mem_write(state+8,f[484:528]);self.m.mem_write(request,f[528:600]);self.setup()
  for reg,v in ((x.UC_X86_REG_RCX,body),(x.UC_X86_REG_RDX,view),(x.UC_X86_REG_R8,word(380)),(x.UC_X86_REG_R9,word(384))):self.m.reg_write(reg,v)
  self.write(self.sp+0x28,'<Q',aim);self.run(0x143666d20);self.setup();flags=word(600)
  for reg,v in ((x.UC_X86_REG_RCX,state),(x.UC_X86_REG_RDX,request),(x.UC_X86_REG_R8,request+12),(x.UC_X86_REG_R9,bool(flags&1))):self.m.reg_write(reg,v)
  for o,p in ((0x28,request+24),(0x30,request+36),(0x60,request+48),(0x68,request+60)):self.write(self.sp+o,'<Q',p)
  for o,v in ((0x38,bool(flags&2)),(0x50,bool(flags&4)),(0x58,word(612)&255)):self.write(self.sp+o,'<B',v)
  self.m.mem_write(self.sp+0x40,f[604:608]);self.m.mem_write(self.sp+0x48,f[608:612]);self.run(0x14550b1f0)
  return bytes(self.m.mem_read(aim,92))+bytes(self.m.mem_read(state+8,44))+bytes(4)
