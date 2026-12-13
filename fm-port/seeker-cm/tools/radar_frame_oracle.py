import hashlib,struct
import capstone as cs
from unicorn import x86_const as x
from finite_oracle import FiniteOracle
START,END=0x14413b820,0x14413cd6c
class RadarFrameOracle(FiniteOracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary);code=self.pe.read(START,END-START);self.map(START,code);self.hashes[hex(START)]=hashlib.sha256(code).hexdigest();md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for ins in md.disasm(code,START):
   for op in ins.operands:
    if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
     a=ins.address+ins.size+op.mem.disp;n=max(op.size,16);self.map(a,self.pe.read(a,n) if self.pe.offset(a) is not None else bytes(n))
 def guard(self,m,address,size,_):
  if START<=address<END:return
  return super().guard(m,address,size,_)
 def evaluate_radar_frame(self,f):
  props,query,result=(self.base+n for n in (0x1000,0x8000,0x9000));self.m.mem_write(props,f[:336]);self.m.mem_write(query,f[336:552]);self.write(query+0x80,'<Q',props);self.m.mem_write(result-16,b'\xa5'*128);self.m.mem_write(result,f[552:648]);self.fused=bool(struct.unpack_from('<I',f,652)[0]);self.map(0x14808da4c,f[648:649]);self.m.mem_write(self.sp,bytes(0x100));self.write(self.sp,'<Q',self.stop)
  for reg,v in ((x.UC_X86_REG_RCX,query),(x.UC_X86_REG_RDX,result),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(reg,v)
  self.m.emu_start(START,self.stop,count=200000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Original instruction budget')
  if bytes(self.m.mem_read(result-16,16))!=b'\xa5'*16 or bytes(self.m.mem_read(result+96,16))!=b'\xa5'*16:raise ValueError('Result canary')
  if bytes(self.m.mem_read(props,336))!=f[:336]:raise ValueError('Loaded properties modified')
  return struct.pack('<I',self.m.reg_read(x.UC_X86_REG_RAX)&255)+bytes(self.m.mem_read(result,96))
