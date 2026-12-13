import struct,hashlib
import capstone as cs
from unicorn import x86_const as x
from filter_oracle import FilterOracle
RANGES={0x1434f14b0:0x1434f1761,0x1434f1770:0x1434f1add,0x1434f00b0:0x1434f042b}
class DesignationOracle(FilterOracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary);md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a,e in RANGES.items():
   code=self.pe.read(a,e-a);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest();self.map(a,code)
   for ins in md.disasm(code,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      addr=ins.address+ins.size+op.mem.disp;n=max(op.size,16);self.map(addr,self.pe.read(addr,n) if self.pe.offset(addr) is not None else bytes(n))
 def guard(self,m,address,size,_):
  if any(a<=address<e for a,e in RANGES.items()):return
  return super().guard(m,address,size,_)
 def evaluate_designation(self,f):
  props,state,q,direction,rate=(self.base+n for n in (0x1000,0x8000,0x9000,0xa000,0xb000));mode=struct.unpack_from('<I',f,108)[0]
  self.m.mem_write(props,f[:36]);self.m.mem_write(state-16,b'\xa5'*64);self.m.mem_write(state,f[36:68]);self.m.mem_write(q,f[68:84]);self.m.mem_write(direction,f[84:96]);self.m.mem_write(rate,f[96:108])
  self.m.mem_write(self.sp,bytes(0x100));self.write(self.sp,'<Q',self.stop);self.write(self.sp+0x28,'<Q',state);self.write(self.sp+0x30,'<I',mode)
  for reg,v in ((x.UC_X86_REG_RCX,q),(x.UC_X86_REG_RDX,direction),(x.UC_X86_REG_R8,rate),(x.UC_X86_REG_R9,props),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(reg,v)
  self.m.emu_start(0x1434f1770 if mode==2 else 0x1434f14b0,self.stop,count=100000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Original instruction budget')
  if bytes(self.m.mem_read(state-16,16))!=b'\xa5'*16 or bytes(self.m.mem_read(state+32,16))!=b'\xa5'*16:raise ValueError('State canary')
  return bytes(self.m.mem_read(state,32))+struct.pack('<I',0 if mode==2 else self.m.reg_read(x.UC_X86_REG_RAX)&255)
