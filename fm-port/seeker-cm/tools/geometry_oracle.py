import hashlib,struct
from unicorn import x86_const as x
from native_oracle import Oracle
START,END=0x1434006e0,0x143400a4f
class GeometryOracle(Oracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary);code=self.pe.read(START,END-START);self.map(START,code);self.hashes={hex(START):hashlib.sha256(code).hexdigest()}
  self.map(self.base+0x20000,bytes(1048576))
 def guard(self,m,address,size,_):
  if START<=address<END:return
  return super().guard(m,address,size,_)
 def update(self,count,valid,generation,limit,local,world,parents):
  if len(local)!=64*count or len(world)!=64*count or len(parents)!=2*count:raise ValueError('Geometry input widths')
  if count>4096:raise ValueError('Owned geometry arena ceiling')
  tree=self.base+0x20000;data=self.base+0x21000
  self.m.mem_write(tree,bytes(48));self.write(tree+0x10,'<H',count);self.write(tree+0x14,'<i',valid);self.write(tree+0x1c,'<I',generation);self.write(tree+0x20,'<Q',data)
  if count:self.m.mem_write(data,world+local+parents)
  self.m.mem_write(self.sp,bytes(0x100));self.write(self.sp,'<Q',self.stop)
  for r,v in ((x.UC_X86_REG_RCX,tree),(x.UC_X86_REG_RDX,limit),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(r,v)
  self.m.emu_start(START,self.stop,count=1000000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Geometry instruction budget')
  return (struct.unpack('<i',self.m.mem_read(tree+0x14,4))[0],struct.unpack('<I',self.m.mem_read(tree+0x1c,4))[0],bytes(self.m.mem_read(data,64*count)))
 def evaluate_geometry(self,f):
  count,valid,generation,limit=struct.unpack_from('<IiII',f)
  if count>32:raise ValueError('Geometry fixture count')
  valid,generation,world=self.update(count,valid,generation,limit,f[16:16+64*count],f[2064:2064+64*count],f[4112:4112+2*count])
  return struct.pack('<iI',valid,generation)+world+f[2064+64*count:4112]
