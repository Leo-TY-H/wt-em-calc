"""Complete current common initializer with observable typed virtual services."""
import hashlib,struct
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from native_oracle import Oracle
RANGE=(0x14142f3c0,0x14142f6d6)
class CmFactoryInitializeOracle(Oracle):
 def __init__(self,repo,binary):
  self.services={0x14023b4a0:1,0x22001f100:2,0x22001f110:3,0x22001f120:4,0x1400ed210:5};super().__init__(repo,binary);self.hashes={};md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  a,e=RANGE;code=self.pe.read(a,e-a);self.map(a,code);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest()
  for ins in md.disasm(code,a):
   for op in ins.operands:
    if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
     p=ins.address+ins.size+op.mem.disp;n=max(16,op.size);self.map(p,self.pe.read(p,n) if self.pe.offset(p) is not None else bytes(n))
  self.map(self.base+0x20000,bytes(0x18000));self.m.hook_add(uc.UC_HOOK_CODE,self.service)
  for a in self.services:self.map(a,b'\xc3')
 def guard(self,m,a,size,_):
  if a in self.services or RANGE[0]<=a<RANGE[1]:return
  return super().guard(m,a,size,_)
 def service(self,m,a,size,_):
  if a not in self.services:return
  kind=self.services[a];self.events.append(kind);word=lambda n:struct.unpack_from('<I',self.fixture,n)[0]
  if kind==1:self.write(self.base+0x20064,'<I',word(0)|((word(8)>>1)&1))
  elif kind==2:m.reg_write(x.UC_X86_REG_RAX,self.base+0x2a000)
  elif kind==3:
   self.option=bytes(m.mem_read(m.reg_read(x.UC_X86_REG_RDX),1))[0]
   if word(88):self.write(self.base+0x20244,'<f',123.)
  elif kind==4:
   self.seed=struct.unpack('<I',m.mem_read(m.reg_read(x.UC_X86_REG_R9),4))[0];frame=struct.unpack('<14I',m.mem_read(m.reg_read(x.UC_X86_REG_R8),56));self.frame_hash=0
   for v in frame:self.frame_hash=((self.frame_hash*33)^v)&0xffffffff
  else:
   if bytes(m.mem_read(m.reg_read(x.UC_X86_REG_RDX),8))!=b'p_brake\0' or m.reg_read(x.UC_X86_REG_R8)!=7 or (m.reg_read(x.UC_X86_REG_R9)&0xffffffff)!=0xcf6d97ac:raise ValueError('Animation lookup ABI')
   m.reg_write(x.UC_X86_REG_RAX,word(84))
  sp=m.reg_read(x.UC_X86_REG_RSP);m.reg_write(x.UC_X86_REG_RIP,struct.unpack('<Q',m.mem_read(sp,8))[0]);m.reg_write(x.UC_X86_REG_RSP,sp+8)
 def evaluate(self,f):
  if len(f)!=160:raise ValueError('Initializer wire')
  self.fixture=f;self.events=[];self.option=self.seed=self.frame_hash=0;word=lambda n:struct.unpack_from('<I',f,n)[0];flags=word(8)
  body,owner,world,network,optional,attached,props,model=(self.base+n for n in (0x20000,0x21000,0x24000,0x26000,0x27000,0x28000,0x2a000,0x2b000))
  self.m.mem_write(body,bytes(0x16000));self.write(body,'<Q',self.base+0x2d000);self.write(self.base+0x2d1b0,'<Q',0x22001f100)
  self.write(body+0x58,'<Q',(owner if flags&1 else 0)|((flags>>1)&1));self.write(body+0x64,'<I',word(4));self.write(body+0x68,'<B',0x7f)
  self.write(owner+0x58,'<B',word(12));self.write(owner+0x1010,'<B',word(16));self.write(body+0x6b8,'<Q',attached if flags&4 else 0)
  self.write(body+0x672,'<B',word(20));self.write(body+0x45c,'<I',word(24));self.write(body+0x6c8,'<I',word(28));self.m.mem_write(body+0x244,f[96:152]);self.write(props+0x84,'<B',int(bool(flags&16)))
  self.write(attached,'<Q',self.base+0x2e000);self.write(self.base+0x2e008,'<2Q',0x22001f110,0x22001f120)
  self.write(body+0x3e0,'<Q',model if flags&8 else 0);self.write(model+0x10,'<Q',self.base+0x2f000)
  self.map(0x147b8ed50,f[:4]);self.map(0x147bbe898,struct.pack('<Q',world));self.map(0x147b96d30,struct.pack('<Q',network if word(36) else 0));self.map(0x147baa34b,bytes([word(40),word(44)]));self.write(world+0x410,'<Q',optional if word(48) else 0);self.write(optional+0x5e9,'<B',word(52));self.m.mem_write(network+0x70,f[56:64]);self.m.mem_write(world+0x2e0,f[64:72]);self.m.mem_write(optional+0x638,f[72:80])
  self.m.mem_write(self.sp,bytes(256));self.write(self.sp,'<Q',self.stop)
  for reg,v in ((x.UC_X86_REG_RCX,body),(x.UC_X86_REG_XMM1,word(32)),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(reg,v)
  self.m.emu_start(RANGE[0],self.stop,count=10000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Initializer instruction budget')
  result=bytearray(160)
  for dst,src,n in ((0,0x710,4),(4,0x71c,4),(8,0x384,4),(12,0x388,4),(16,0x38c,4),(20,0x734,1),(21,0x68,1),(24,0x400,80),(104,0x450,8),(112,0x6c8,4),(116,0x3e8,4),(120,0x64,4)):result[dst:dst+n]=self.m.mem_read(body+src,n)
  result[22]=self.option;events=0
  for event in self.events:events=(events<<4)|event
  struct.pack_into('<IQII',result,124,len(self.events),events,self.seed,self.frame_hash);return bytes(result)
