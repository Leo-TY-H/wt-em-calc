import hashlib,struct
import capstone as cs
from unicorn import x86_const as x
from native_oracle import Oracle
RANGES={0x143165180:0x143165445,0x144c58a60:0x144c58c58,0x144c58560:0x144c5893d}
class EngineOracle(Oracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary);self.hashes={};self.map(self.base+0x20000,bytes(0x20000));md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a,e in RANGES.items():
   code=self.pe.read(a,e-a);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest();self.map(a,code)
   for ins in md.disasm(code,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      addr=ins.address+ins.size+op.mem.disp;n=max(op.size,16);self.map(addr,self.pe.read(addr,n) if self.pe.offset(addr) is not None else bytes(n))
 def guard(self,m,address,size,_):
  if any(a<=address<e for a,e in RANGES.items()):return
  return super().guard(m,address,size,_)
 def entry(self,address,args,stack):
  self.m.mem_write(self.sp,bytes(0x100));self.write(self.sp,'<Q',self.stop)
  for offset,fmt,v in stack:self.write(self.sp+offset,fmt,v)
  for reg,v in ((x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80),*args):self.m.reg_write(reg,v)
  self.m.emu_start(address,self.stop,count=50000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Original instruction budget')
 def evaluate_engine(self,f):
  word=lambda off:struct.unpack_from('<I',f,off)[0]
  engine,props,fm,turbine,density,speed,cells,modes,indices,result=(self.base+n for n in (0x21000,0x22000,0x23000,0x2c000,0x2d000,0x2d100,0x2d200,0x2d400,0x2d500,0x2e000))
  self.m.mem_write(engine,bytes(0x400));self.m.mem_write(props,bytes(0x300));self.m.mem_write(turbine,bytes(0x200))
  self.write(engine,'<Q',props);self.write(engine+0x320,'<Q',turbine);self.write(props,'<B',word(0))
  for src,dst in ((4,0xc),(8,0x10),(12,0x144),(16,0x15c),(20,0x1ec),(24,0x1e4)):self.m.mem_write(props+dst,f[src:src+4])
  self.write(props+0x24a,'<B',word(28));self.m.mem_write(fm+0x1560,f[48:56]);self.m.mem_write(fm+0x1618,f[56:64]);self.m.mem_write(fm+0x8264,f[64:68]);self.m.mem_write(0x147b23b1c,bytes([word(40)]));self.m.mem_write(0x147b23d00,f[68:72]);self.m.mem_write(0x147b23cfc,f[72:76])
  self.m.mem_write(turbine+0x38,f[76:92]);self.m.mem_write(turbine+0x48,f[92:96]);self.m.mem_write(turbine+0x70,f[96:100]);self.write(turbine,'<Q',density);self.m.mem_write(turbine+0x10,f[100:104]);self.write(turbine+0x20,'<Q',speed);self.m.mem_write(turbine+0x30,f[104:108]);self.write(turbine+0x50,'<Q',cells);self.m.mem_write(turbine+0x60,f[108:112]);self.m.mem_write(turbine+0xb0,f[112:116]);self.m.mem_write(turbine+0xa8,f[116:120]);self.write(turbine+0x98,'<Q',modes)
  for address,data in ((density,f[120:136]),(speed,f[136:152]),(cells,f[152:408]),(modes,f[408:456]),(turbine+0xb4,f[456:536])):self.m.mem_write(address,data)
  self.m.mem_write(result-16,b'\xa5'*80)
  self.entry(0x143165180,((x.UC_X86_REG_RCX,engine),(x.UC_X86_REG_RDX,fm),(x.UC_X86_REG_XMM2,word(32)),(x.UC_X86_REG_R9,word(36))),[(0x28,'<Q',result),(0x30,'<Q',result+4),(0x38,'<Q',result+8)])
  self.m.mem_write(indices,f[552:560])
  self.entry(0x144c58a60,((x.UC_X86_REG_RCX,turbine),(x.UC_X86_REG_RDX,indices),(x.UC_X86_REG_XMM2,word(536)),(x.UC_X86_REG_XMM3,word(540))),[(0x28,'<I',word(64)),(0x30,'<I',word(544)),(0x38,'<I',word(548)),(0x40,'<Q',result+12),(0x48,'<Q',result+16),(0x50,'<Q',result+20)])
  self.m.mem_write(result+40,bytes(self.m.mem_read(indices,8)));self.m.mem_write(indices,bytes(8))
  self.entry(0x144c58560,((x.UC_X86_REG_RCX,turbine),(x.UC_X86_REG_RDX,indices),(x.UC_X86_REG_XMM2,word(536)),(x.UC_X86_REG_XMM3,word(540))),[(0x30,'<Q',result+24),(0x38,'<Q',result+28),(0x40,'<Q',result+32),(0x48,'<Q',result+36)])
  if bytes(self.m.mem_read(result-16,16))!=b'\xa5'*16 or bytes(self.m.mem_read(result+48,16))!=b'\xa5'*16:raise ValueError('Output canary')
  return bytes(self.m.mem_read(result,48))
