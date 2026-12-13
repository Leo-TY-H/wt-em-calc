import hashlib,struct
from unicorn import x86_const as x
from engine_oracle import EngineOracle
class ProgramOracle(EngineOracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary)
  for a,e in ((0x140d70360,0x140d703ca),(0x140d703d0,0x140d7042d)):
   code=self.pe.read(a,e-a);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest();self.map(a,code)
  self.map(0x1472d73b8,self.pe.read(0x1472d73b8,24));self.trigger_count=0
 def guard(self,m,address,size,_):
  if 0x140d70360<=address<0x140d703ca or 0x140d703d0<=address<0x140d7042d:return
  return super().guard(m,address,size,_)
 def evaluate_program(self,f):
  state,config,unit,fm=(self.base+n for n in (0x21000,0x21100,0x22000,0x27000));self.m.mem_write(state,f[:12]);self.m.mem_write(config,f[12:24]);self.write(unit+0x3228,'<Q',fm)
  self.m.mem_write(fm+0x4268,f[32:40]);self.m.mem_write(fm+0xa0e3,f[40:41]);self.m.mem_write(fm+0x423c,f[41:42]);result=bytearray()
  for tick in range(64):
   self.entry(0x140d70360,((x.UC_X86_REG_RCX,state),(x.UC_X86_REG_RDX,config),(x.UC_X86_REG_XMM2,struct.unpack_from('<I',f,24)[0])),[])
   fired=self.m.reg_read(x.UC_X86_REG_RAX)&255
   if fired:
    self.entry(0x140d703d0,((x.UC_X86_REG_RCX,struct.unpack_from('<I',f,28)[0]),(x.UC_X86_REG_RDX,unit)),[]);self.trigger_count+=1
   result.extend(self.m.mem_read(state,12));result.extend(struct.pack('<I',fired));result.extend(self.m.mem_read(fm+0x4268,8));result.extend(self.m.mem_read(fm+0xa0e3,1));result.extend(self.m.mem_read(fm+0x423c,1));result.extend(f[42:44])
  return bytes(result)
