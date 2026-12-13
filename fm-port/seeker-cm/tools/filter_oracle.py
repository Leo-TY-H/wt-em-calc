import struct,hashlib
import capstone as cs
from unicorn import x86_const as x
from finite_oracle import FiniteOracle
FUNCTIONS={0x1434f1c60:0x1434f2204,0x1434f2210:0x1434f2574,0x146c6f868:0x146c6fc58}
class FilterOracle(FiniteOracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary);md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a,e in FUNCTIONS.items():
   if self.pe.function(a)!=(a,e):raise ValueError('Function boundaries changed')
   code=self.pe.read(a,e-a);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest();self.map(a,code)
   for ins in md.disasm(code,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      addr=ins.address+ins.size+op.mem.disp;n=max(op.size,16);self.map(addr,self.pe.read(addr,n) if self.pe.offset(addr) is not None else bytes(n))
  self.map(0x1476b8d30,self.pe.read(0x1476b8d30,241*8))
 def guard(self,m,address,size,_):
  if any(a<=address<e for a,e in FUNCTIONS.items()):return
  return super().guard(m,address,size,_)
 def evaluate_filter(self,fixture):
  props,state,q,measurement=(self.base+n for n in (0x1000,0x8000,0x9000,0xa000))
  self.m.mem_write(props,fixture[:36]);self.m.mem_write(state-16,b'\xa5'*64);self.m.mem_write(state,fixture[36:68]);self.m.mem_write(q,fixture[68:84]);self.m.mem_write(measurement,fixture[84:96])
  lock,authored,coast=struct.unpack_from('<3I',fixture,100);self.m.mem_write(self.sp,bytes(0x100));self.write(self.sp,'<Q',self.stop)
  if coast:
   args=((x.UC_X86_REG_RDX,lock),(x.UC_X86_REG_R8,authored),(x.UC_X86_REG_R9,props));self.m.mem_write(self.sp+0x28,fixture[96:100]);self.write(self.sp+0x30,'<Q',state);entry=0x1434f2210
  else:
   args=((x.UC_X86_REG_RDX,measurement),(x.UC_X86_REG_R8,lock),(x.UC_X86_REG_R9,authored));self.write(self.sp+0x28,'<Q',props);self.m.mem_write(self.sp+0x30,fixture[96:100]);self.write(self.sp+0x38,'<Q',state);entry=0x1434f1c60
  for reg,v in ((x.UC_X86_REG_RCX,q),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80),*args):self.m.reg_write(reg,v)
  self.m.emu_start(entry,self.stop,count=100000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Original instruction budget')
  if bytes(self.m.mem_read(state-16,16))!=b'\xa5'*16 or bytes(self.m.mem_read(state+32,16))!=b'\xa5'*16:raise ValueError('State canary overwrite')
  return bytes(self.m.mem_read(state,32))
