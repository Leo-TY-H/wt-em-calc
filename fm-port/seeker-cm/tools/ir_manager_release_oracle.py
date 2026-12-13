"""Original shared aircraft release-gate blocks and their actual gear helper."""
import hashlib,struct
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from native_oracle import Oracle
RANGES={0x14148c230:0x14148c408,0x14148d368:0x14148d427,0x14147f7b0:0x14147f91a,0x140e031c0:0x140e03396}
SERVICES={0x14147f230,0x22001f100,0x22001f110,0x22001f120,0x22001f130,0x22001f140,0x22001f150}
class IrReleaseOracle(Oracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary);self.hashes={};md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a,e in RANGES.items():
   code=self.pe.read(a,e-a);self.map(a,code);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest()
   for ins in md.disasm(code,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      p=ins.address+ins.size+op.mem.disp;n=max(16,op.size);self.map(p,self.pe.read(p,n) if self.pe.offset(p) is not None else bytes(n))
  for a in SERVICES:self.map(a,b'\xc3')
  self.m.hook_add(uc.UC_HOOK_CODE,self.service)
 def guard(self,m,a,size,_):
  if a in SERVICES or any(lo<=a<hi for lo,hi in RANGES.items()):return
  return super().guard(m,a,size,_)
 def trace(self,*values):
  for value in struct.pack('<'+'I'*len(values),*values):self.digest=((self.digest^value)*1099511628211)&0xffffffffffffffff
 def service(self,m,a,size,_):
  if a not in SERVICES:return
  sp=m.reg_read(x.UC_X86_REG_RSP);r=lambda reg:m.reg_read(getattr(x,'UC_X86_REG_'+reg));f=self.fixture;answer=0
  if a==0x14147f230:
   unavailable=m.mem_read(sp+0x28,1)[0];self.trace(1,r('RDX')&0xffffffff,r('R8')&255,r('R9')&0xffffffff,unavailable);answer=self.base+0x12000 if f[1 if unavailable else 0] else 0
  elif a==0x22001f150:
   index=(r('RCX')-self.base-0x7100)//32;self.trace(7,index,r('RDX')&255);answer=f[136+index]
  else:
   index=(a-0x22001f100)//16;self.trace(2+index)
   if index<2:m.reg_write(x.UC_X86_REG_XMM0,struct.unpack_from('<I',f,8+index*4)[0])
   else:m.mem_write(r('RDX'),f[16+(index-2)*8:24+(index-2)*8]);answer=r('RDX')
  m.reg_write(x.UC_X86_REG_RAX,answer);m.reg_write(x.UC_X86_REG_RIP,struct.unpack('<Q',m.mem_read(sp,8))[0]);m.reg_write(x.UC_X86_REG_RSP,sp+8)
 def evaluate(self,f):
  self.fixture=f;self.digest=14695981039346656037;word=lambda o:struct.unpack_from('<I',f,o)[0]
  unit,controller,system,descriptors,physics,params,gun=(self.base+n for n in (0x1000,0x3000,0x5000,0x6000,0x8000,0x11000,0x12000))
  self.m.mem_write(unit,bytes(0x13000));self.write(controller+0x248,'<Q',unit);self.write(unit+0x94,'<I',0x8001);self.write(unit+0xd08,'<Q',physics);self.m.mem_write(physics+0x3394,f[3:4]);self.write(unit+0x10c0,'<Q',system);self.write(unit+0x3228,'<Q',physics)
  self.write(system+0x338,'<QQ',descriptors,descriptors+word(120)*24);self.write(descriptors+0x120,'<Qi',self.base+0x7000,struct.unpack_from('<i',f,124)[0]);self.write(physics+0x6cd8,'<Q',params);self.m.mem_write(physics+0x1860,f[128:136])
  for j in range(4):self.write(self.base+0x7000+j*8,'<Q',self.base+0x7100+j*32);self.write(self.base+0x7100+j*32,'<Q',self.base+0x7300)
  self.write(self.base+0x73d0,'<Q',0x22001f150)
  for j,offset in enumerate((0xc4,0xfc,0x134,0x16c,0x1a4,0x1dc,0x214)):self.m.mem_write(params+offset,f[140+j:141+j])
  self.write(gun,'<Q',gun+0x100)
  for j,offset in enumerate((0x1a8,0x1b8,0x1c0,0x1c8,0x1b0)):self.write(gun+0x100+offset,'<Q',0x22001f100+j*16)
  for offset,source,n in ((0x2b50,40,4),(0x2b64,44,4),(0x8264,48,4),(0x8688,56,8),(0x15b0,64,24)):self.m.mem_write(physics+offset,f[source:source+n])
  self.m.mem_write(unit+0xcfc,f[52:56])
  for address,offset in ((0x147b23d00,88),(0x147b23cfc,92),(0x147b23cec,96)):self.map(address,f[offset:offset+4])
  self.m.mem_write(self.sp,bytes(0x800));self.write(self.sp+0x80,'<Q',physics);self.write(self.sp+0x40,'<Q',unit)
  for reg,value in ((x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_R12,controller),(x.UC_X86_REG_R15,word(4)),(x.UC_X86_REG_RSI,unit),(x.UC_X86_REG_XMM15,0x437f0000),(x.UC_X86_REG_XMM11,0x3b808081),(x.UC_X86_REG_XMM12,0xb4000000),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(reg,value)
  self.m.emu_start(0x14148c230,0x14148c408,count=200000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=0x14148c408:raise ValueError('Release block instruction budget')
  return struct.pack('<IQI',self.m.reg_read(x.UC_X86_REG_RBX)&255,self.digest,0)
