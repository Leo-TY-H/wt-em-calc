"""Execute the exact current ammunition-mixture classification slice."""
import hashlib,struct
from unicorn import x86_const as x
from native_oracle import Oracle
START,END=0x1414665c4,0x1414667df
class ClassificationOracle(Oracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary);code=self.pe.read(START,END-START);self.map(START,code)
  self.hashes={hex(START):hashlib.sha256(code).hexdigest()}
 def guard(self,m,address,size,_):
  if START<=address<END:return
  return super().guard(m,address,size,_)
 def classify(self,packet,weights):
  if len(packet)!=844 or len(weights)!=8:raise ValueError('Classification packet')
  sp=self.base+0x10000;group=self.base+0x12000
  self.m.mem_write(sp+0x2e0,packet);self.m.mem_write(group+0x8c,weights)
  self.m.reg_write(x.UC_X86_REG_RSP,sp);self.m.reg_write(x.UC_X86_REG_RBX,group);self.m.reg_write(x.UC_X86_REG_XMM7,0);self.m.reg_write(x.UC_X86_REG_MXCSR,0x1f80)
  self.m.emu_start(START,END,count=1000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=END:raise ValueError('Classification instruction budget')
  return bytes(self.m.mem_read(group+0x8c,8))
