import hashlib,struct
import capstone as cs
from unicorn import x86_const as x
from rocket_signature_oracle import RocketSignatureOracle
class ProjectileMaximumOracle(RocketSignatureOracle):
 def __init__(self,repo,binary):
  self.maximum_ranges={};super().__init__(repo,binary);md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a in (0x141415840,0x143882d70,0x143881f70):
   e=self.pe.function(a)[1];self.maximum_ranges[a]=e;code=self.pe.read(a,e-a);self.map(a,code);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest()
   for ins in md.disasm(code,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      at=ins.address+ins.size+op.mem.disp;n=max(op.size,16);self.map(at,self.pe.read(at,n) if self.pe.offset(at) is not None else bytes(n))
 def guard(self,m,address,size,_):
  if any(a<=address<e for a,e in self.maximum_ranges.items()):return
  return super().guard(m,address,size,_)
 def evaluate(self,f):
  setup=bytearray(f[:1472]);struct.pack_into('<I',setup,0,1);struct.pack_into('<I',setup,472+68,0)
  super().evaluate_rocket(bytes(setup)) # Separate setup invocation; its result is not compared as maximum.
  source=self.base+0x20000;rows=self.base+0x29000;word=lambda n:struct.unpack_from('<I',f,n)[0]
  self.map(0x14805f0e8,f[540:544]);self.m.mem_write(source+0x248,f[1472:1476])
  for at,n in ((0x147b23d00,1476),(0x147b23cf8,1480),(0x14805f0a8,1484),(0x14805f0b0,1488),(0x14805f0c0,1540)):self.map(at,f[n:n+4])
  self.map(0x14805f0b8,struct.pack('<Q',rows));self.m.mem_write(rows,f[1492:1540]);self.m.mem_write(self.sp,bytes(0x100));self.write(self.sp,'<Q',self.stop)
  for reg,v in ((x.UC_X86_REG_RCX,source),(x.UC_X86_REG_RDX,word(472)),(x.UC_X86_REG_R8,word(476)),(x.UC_X86_REG_XMM3,word(488)),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(reg,v)
  self.m.emu_start(0x141415840,self.stop,count=200000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Maximum signature instruction budget')
  return bytes(4)+struct.pack('<I',self.m.reg_read(x.UC_X86_REG_XMM0)&0xffffffff)
