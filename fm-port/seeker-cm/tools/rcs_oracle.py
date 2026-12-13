import hashlib,struct
from unicorn import x86_const as x
from native_oracle import Oracle
START,END=0x14141c406,0x14141c42c
class RcsOracle(Oracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary);code=self.pe.read(START,END-START);self.map(START,code)
  self.hashes={hex(START):hashlib.sha256(code).hexdigest()}
  for a in (0x14805f148,0x14805f14c):self.map(a,bytes(4))
 def guard(self,m,address,size,_):
  if START<=address<END:return
  return super().guard(m,address,size,_)
 def evaluate_rcs(self,f):
  caliber,length,coefficient,exponent,dispatch=struct.unpack('<4fI',f)
  self.cpu_dispatch=dispatch;geometry=self.base+0x3000;asset=self.base+0x4000
  self.write(geometry,'<f',caliber);self.write(geometry+0x30,'<f',length);self.write(asset+0x5fc,'<I',0xa5a5a5a5)
  self.write(0x14805f148,'<f',coefficient);self.write(0x14805f14c,'<f',exponent)
  for r,v in ((x.UC_X86_REG_RAX,geometry),(x.UC_X86_REG_RSI,asset),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(r,v)
  self.m.emu_start(START,END,count=10000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=END:raise ValueError('RCS instruction budget')
  return struct.pack('<I',1)+bytes(self.m.mem_read(asset+0x5fc,4))
