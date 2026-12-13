"""Current exact candidate sorter; no host sorting inside the oracle."""
import hashlib,struct
from unicorn import x86_const as x
from native_oracle import Oracle
START,END=0x14415bd80,0x14415cd70
class RadarSortOracle(Oracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary)
  if self.pe.function(START)!=(START,END):raise ValueError('Current candidate-sort boundary')
  data=self.pe.read(START,END-START);self.map(START,data);self.hashes={hex(START):hashlib.sha256(data).hexdigest()}
 def guard(self,m,address,size,_):
  if START<=address<END:return
  return super().guard(m,address,size,_)
 def evaluate(self,f):
  if len(f)!=3088:raise ValueError('Sort wire')
  count,budget=struct.unpack_from('<II',f)
  if count>256:raise ValueError('Sort row bound')
  if budget==0xffffffff:budget=max(0,count.bit_length()-1)
  rows=self.base+0x4000;self.m.mem_write(rows-16,b'\xa5'*3104);self.m.mem_write(rows,f[16:]);self.m.mem_write(self.sp,bytes(0x100));self.write(self.sp,'<Q',self.stop)
  for reg,v in ((x.UC_X86_REG_RCX,rows),(x.UC_X86_REG_RDX,rows+count*12),(x.UC_X86_REG_R8,budget),(x.UC_X86_REG_R9,1),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(reg,v)
  self.m.emu_start(START,self.stop,count=1000000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Sort instruction budget')
  if bytes(self.m.mem_read(rows-16,16))!=b'\xa5'*16 or bytes(self.m.mem_read(rows+3072,16))!=b'\xa5'*16:raise ValueError('Sort row canary')
  return bytes(self.m.mem_read(rows,3072))
