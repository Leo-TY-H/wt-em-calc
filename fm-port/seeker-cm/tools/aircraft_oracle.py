import hashlib,struct
import capstone as cs
from unicorn import x86_const as x
from engine_oracle import EngineOracle
class AircraftOracle(EngineOracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary);self.map(self.base+0x40000,bytes(0x40000));a,e=0x14411c5e0,0x14411d7cb
  code=self.pe.read(a,e-a);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest();self.map(a,code);self.map(0x14734f358,self.pe.read(0x14734f358,24))
  md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for ins in md.disasm(code,a):
   for op in ins.operands:
    if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
     addr=ins.address+ins.size+op.mem.disp;n=max(op.size,16);self.map(addr,self.pe.read(addr,n) if self.pe.offset(addr) is not None else bytes(n))
 def guard(self,m,address,size,_):
  if 0x14411c5e0<=address<0x14411d7cb:return
  return super().guard(m,address,size,_)
 def evaluate_aircraft(self,f):
  word=lambda off:struct.unpack_from('<I',f,off)[0]
  if word(184):raise ValueError('Propeller branch is a separate dependency')
  self.cpu_dispatch=word(276)
  fm,owner,query,result,estate,rows=(self.base+n for n in (0x23000,0x40000,0x2e000,0x2f000,0x2f100,0x2f200))
  self.m.mem_write(query,f);self.m.mem_write(result-16,b'\xa5'*92)
  self.m.mem_write(fm+0x7330,f[140:144]);self.m.mem_write(fm+0x7358,f[144:148]);self.m.mem_write(fm+0x1560,f[152:160]);self.m.mem_write(fm+0x1618,f[160:168]);self.m.mem_write(fm+0x8264,f[168:172]);self.m.mem_write(0x147b23d00,f[172:176]);self.m.mem_write(0x147b23cfc,f[176:180]);self.m.mem_write(0x147b23b1c,bytes([word(188)]))
  self.write(fm+0x55a0,'<Q',owner);self.m.mem_write(owner+0x25f78,f[180:184]);self.write(owner+0x26000,'<I',0)
  for j,address in enumerate((0x14805f084,0x14805f0d8,0x14805f0d0,0x14805f0d4,0x14805f0e0,0x14805f15c,0x14805f160,0x14805f164,0x14805f078,0x14805f128,0x14805f12c,0x147b29640,0x147b29644,0x147b29648,0x14805f094,0x14805f098,0x14805f09c,0x147b23cf8,0x14805f0a8,0x14805f0ac,0x14805f0c0)):
   self.map(address,f[192+j*4:196+j*4])
  self.map(0x14805f0b8,struct.pack('<Q',rows));self.m.mem_write(rows,f[280:328])
  for i in range(4):
   a=328+i*136;engine=self.base+0x68000+i*0x4000;props=engine+0x1000;transform=engine+0x1400;nozzles=engine+0x1800;turbine=engine+0x2000
   self.write(owner+0x25f80+i*8,'<Q',engine);self.write(engine,'<QQ',props,transform);self.write(engine+0x12,'<B',word(a+40));self.write(engine+0x320,'<QQ',turbine,nozzles)
   self.write(props,'<B',word(a));self.write(props+0x24a,'<B',word(a+28))
   for source,dest in ((4,0xc),(8,0x10),(12,0x144),(16,0x15c),(20,0x1ec),(24,0x1e4)):self.m.mem_write(props+dest,f[a+source:a+source+4])
   self.m.mem_write(transform+4,f[a+48:a+72]);self.write(nozzles,'<I',word(a+44))
   for j in range(3):self.m.mem_write(nozzles+0x2c+j*0x198,f[a+72+j*12:a+84+j*12])
   self.m.mem_write(estate+i*4,f[a+32:a+36]);self.write(estate+64+i,'<B',word(a+36))
   self.m.mem_write(turbine+0x38,f[a+108:a+124]);self.m.mem_write(turbine+0x48,f[a+124:a+128]);self.m.mem_write(turbine+0x70,f[a+128:a+132]);self.write(turbine+0x60,'<I',0);self.write(turbine+0xb0,'<I',0)
  self.entry(0x14411c5e0,((x.UC_X86_REG_RCX,result),(x.UC_X86_REG_RDX,query+12),(x.UC_X86_REG_R8,fm),(x.UC_X86_REG_R9,query+36)),[(0x28,'<Q',estate),(0x30,'<I',word(0)),(0x38,'<I',word(4)),(0x40,'<I',word(8)),(0x48,'<Q',query+96),(0x50,'<Q',query+84),(0x58,'<Q',query+108),(0x60,'<Q',query+120),(0x68,'<I',word(132)),(0x70,'<I',word(136)),(0x78,'<f',0.),(0x80,'<f',1./48.)])
  if bytes(self.m.mem_read(result-16,16))!=b'\xa5'*16 or bytes(self.m.mem_read(result+60,16))!=b'\xa5'*16:raise ValueError('Output canary')
  return bytes(4)+bytes(self.m.mem_read(result,60))
