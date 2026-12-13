"""Original ring publication, comparing all records and preserved padding."""
import hashlib,struct
from unicorn import x86_const as x
from native_oracle import Oracle
START,END=0x140decb20,0x140dece85
class IrAircraftHistoryOracle(Oracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary);code=self.pe.read(START,END-START);self.map(START,code);self.hashes={hex(START):hashlib.sha256(code).hexdigest()};self.map(self.base+0x20000,bytes(0x20000))
 def guard(self,m,a,size,_):
  if START<=a<END:return
  return super().guard(m,a,size,_)
 def evaluate_history(self,f):
  word=lambda o:struct.unpack_from('<I',f,o)[0];unit,records,request,physics=(self.base+n for n in (0x20000,0x26000,0x28000,0x30000))
  self.m.mem_write(unit,bytes(0x5000));self.m.mem_write(records,f[:576]);self.write(unit+0x4c88,'<QQ',records,records+576);self.write(unit+0x4ee0,'<QQQ',records+word(576)*64,records+word(580)*64,word(584));self.m.mem_write(unit+0x4ef8,f[588:600]);self.write(unit+0x3228,'<Q',physics)
  self.m.mem_write(physics+0xa0bc,f[660:664]);self.m.mem_write(physics+0x8308,f[664:665]);self.m.mem_write(physics+0x8870,f[668:692]);self.m.mem_write(physics+0x15e0,f[692:716]);self.m.mem_write(request,f[600:660]);self.m.mem_write(self.sp,bytes(0x100));self.write(self.sp,'<Q',self.stop);self.write(self.sp+0x28,'<Q',request+44)
  for reg,v in ((x.UC_X86_REG_RCX,unit),(x.UC_X86_REG_XMM1,struct.unpack_from('<Q',f,600)[0]),(x.UC_X86_REG_R8,request+8),(x.UC_X86_REG_R9,request+32),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(reg,v)
  self.m.emu_start(START,self.stop,count=100000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Aircraft history instruction budget')
  first,end,count=struct.unpack('<3Q',self.m.mem_read(unit+0x4ee0,24))
  return bytes(self.m.mem_read(records,576))+struct.pack('<3I',(first-records)//64,(end-records)//64,count)+bytes(self.m.mem_read(unit+0x4ef8,12))+bytes(4)
