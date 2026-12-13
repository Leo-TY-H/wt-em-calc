"""Original radar allocation/write footprints, inheritance and launch RNG/reset."""
import hashlib,struct
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from designation_oracle import DesignationOracle
RANGES={0x145521420:0x1455215e2,0x145523240:0x1455235e3,0x145524af0:0x145524c1f,0x143668160:0x143668168}
ALLOCATOR=0x22001f100
class RadarFactoryOracle(DesignationOracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary);md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a,e in RANGES.items():
   code=self.pe.read(a,e-a);self.map(a,code);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest()
   for ins in md.disasm(code,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      at=ins.address+ins.size+op.mem.disp;n=max(16,op.size);self.map(at,self.pe.read(at,n) if self.pe.offset(at) is not None else bytes(n))
  for a in (ALLOCATOR,0x14067e2f0):self.map(a,b'\xc3');self.m.hook_add(uc.UC_HOOK_CODE,self.factory_service,begin=a,end=a)
 def guard(self,m,a,size,_):
  if a in (ALLOCATOR,0x14067e2f0) or any(lo<=a<hi for lo,hi in RANGES.items()):return
  return super().guard(m,a,size,_)
 def factory_service(self,m,a,size,_):
  if a==ALLOCATOR:
   requested=m.reg_read(x.UC_X86_REG_RDX)&0xffffffff
   if requested not in (0x100,0x260):raise ValueError('Radar allocation extent')
   m.reg_write(x.UC_X86_REG_RAX,self.base+(0x4000 if requested==0x100 else 0x5000))
  else:
   if m.reg_read(x.UC_X86_REG_RCX)!=self.base+0x7020:raise ValueError('Source channel owner context')
   self.channel=[1,m.reg_read(x.UC_X86_REG_RDX)&255,m.reg_read(x.UC_X86_REG_R8)&255]
  self.return_from_service()
 def run(self,entry,arguments):
  self.m.mem_write(self.sp,bytes(0x100));self.write(self.sp,'<Q',self.stop)
  for reg,value in zip((x.UC_X86_REG_RCX,x.UC_X86_REG_RDX,x.UC_X86_REG_R8,x.UC_X86_REG_R9),arguments):self.m.reg_write(reg,value)
  self.m.reg_write(x.UC_X86_REG_RSP,self.sp);self.m.reg_write(x.UC_X86_REG_MXCSR,0x1f80);self.m.emu_start(entry,self.stop,count=10000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Radar factory instruction ceiling')
 def evaluate(self,f):
  if len(f)!=2816:raise ValueError('Radar factory wire')
  flight,allocator,pre,state,activation,seed,context=[self.base+n for n in (0x1000,0x3000,0x4000,0x5000,0x6000,0x6100,0x6200)]
  self.m.mem_write(flight,f[:1808]);self.m.mem_write(pre-16,b'\xa5'*16+f[1808:2064]+b'\xa5'*16);self.m.mem_write(state-16,b'\xa5'*16+f[2064:2672]+b'\xa5'*16);self.m.mem_write(activation,f[2672:2688]);self.m.mem_write(seed,f[2688:2692]);flags=struct.unpack_from('<I',f,2692)[0]
  self.write(allocator,'<Q',allocator+0x100);self.write(allocator+0x118,'<Q',ALLOCATOR);self.write(context+0x10,'<Q',self.base+0x7000);self.channel=[0,0,0]
  self.run(0x145521420,(flight,allocator,0,0))
  if flags&1:self.m.mem_write(pre+0x68,f[2696:2772]);self.m.mem_write(pre+0xd0,f[2772:2816]);self.m.mem_write(pre+0x5c,f[2063:2064])
  self.run(0x145523240,(pre,allocator,0,0));self.run(0x143668160,(state,activation,0,0))
  if flags&2:self.run(0x145524af0,(state,context,0,seed))
  a=bytearray(self.m.mem_read(pre,256));b=bytearray(self.m.mem_read(state,608))
  for image,offsets in ((a,(0x60,0xc0,0xc8)),(b,(0xc8,0x138,0x140,0x1c8,0x210,0x220,0x258))):
   for at in offsets:struct.pack_into('<Q',image,at,struct.unpack_from('<Q',image,at)[0]-flight+0x10000000)
  for ptr,n in ((pre,256),(state,608)):
   if bytes(self.m.mem_read(ptr-16,16))!=b'\xa5'*16 or bytes(self.m.mem_read(ptr+n,16))!=b'\xa5'*16:raise ValueError('Factory canary')
  return bytes(a)+bytes(b)+bytes(self.m.mem_read(seed,4))+bytes(self.channel)+bytes(5)
