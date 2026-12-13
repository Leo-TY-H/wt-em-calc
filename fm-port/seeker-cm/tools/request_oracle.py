"""Current complete admission control and inline queue instructions.

Owner/damage methods and list/notification services are explicit boundaries.
The charge attachment/visual-only block is supplied; its surrounding numeric
charge accumulation and admission instructions execute unmodified.
"""
import hashlib,struct
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from native_oracle import Oracle
RANGES={0x1413e13d0:0x1413e18e3,0x1413e18f0:0x1413e1f41}
SERVICES={0x14144d6d0:1,0x140fd7c60:2,0x22001f200:3,0x14166db30:4,
 0x1414d0f10:6,0x1414d0e80:7,0x1413e1cfa:8,0x1413e19a6:5,0x1413e18f0:9}
FIELDS=[0x324,0x8cc,0x706,0x325,0x328,0x2e3,0x329,0x4d8,0x62d,0x52a,0x528,0x642,0x2c3,0x641,0x705,0x2e0,0x720]
class RequestOracle(Oracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary);self.map(self.base+0x20000,bytes(0x20000));self.hashes={}
  md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a,e in RANGES.items():
   data=self.pe.read(a,e-a);self.map(a,data);self.hashes[hex(a)]=hashlib.sha256(data).hexdigest()
   for ins in md.disasm(data,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      addr=ins.address+ins.size+op.mem.disp;n=max(16,op.size);self.map(addr,self.pe.read(addr,n) if self.pe.offset(addr) is not None else bytes(n))
  for a in SERVICES:
   if not any(lo<=a<hi for lo,hi in RANGES.items()):self.map(a,b'\xc3')
   self.m.hook_add(uc.UC_HOOK_CODE,self.service,begin=a,end=a)
 def guard(self,m,a,size,_):
  if a in SERVICES or any(lo<=a<hi for lo,hi in RANGES.items()):return
  return super().guard(m,a,size,_)
 def service(self,m,a,size,_):
  event=SERVICES[a]
  if event==9 and not self.kind:return
  if event==5:
   if self.word(29)&4:self.events.append(5)
   m.reg_write(x.UC_X86_REG_RIP,0x1413e1f13);return
  self.events.append(event)
  if event==1:m.reg_write(x.UC_X86_REG_RAX,(self.word(46)>>self.damage_calls)&1);self.damage_calls+=1
  elif event==2:m.reg_write(x.UC_X86_REG_RAX,(self.word(47)>>self.predicate_calls)&1);self.predicate_calls+=1
  elif event==3:m.reg_write(x.UC_X86_REG_XMM0,self.word(44+self.metric_calls));self.metric_calls+=1
  elif event==8:m.reg_write(x.UC_X86_REG_RIP,0x1413e1e02);return
  elif event==9:
   self.queue_event=(self.m.mem_read(self.gun+0x62c,1)[0],m.reg_read(x.UC_X86_REG_RDX)&0xffffffff,self.m.mem_read(self.gun+0x528,1)[0])
   self.write(self.gun+0x528,'<B',self.word(4)&255)
  sp=m.reg_read(x.UC_X86_REG_RSP);m.reg_write(x.UC_X86_REG_RIP,struct.unpack('<Q',m.mem_read(sp,8))[0]);m.reg_write(x.UC_X86_REG_RSP,sp+8)
 def evaluate_request(self,f):
  self.word=lambda n:struct.unpack_from('<I',f,4*n)[0]
  self.kind=self.word(0);self.events=[];self.damage_calls=self.predicate_calls=self.metric_calls=0;self.queue_event=None
  gun=self.gun=self.base+0x20000;props=self.base+0x22000;owner=self.base+0x24000;vt=self.base+0x2a000;fm=self.base+0x30000;world=self.base+0x2c000
  self.m.mem_write(self.base+0x20000,bytes(0x20000));self.m.mem_write(self.sp,bytes(0x100));self.write(self.sp,'<Q',self.stop)
  if self.kind:
   if self.word(1)>6 or self.word(10)>6:raise ValueError('Inline queue domain')
   self.write(gun+0x630,'<I',self.word(1));self.write(gun+0x62c,'<B',self.word(2));self.write(gun+0x528,'<B',self.word(3));self.m.mem_write(gun+0x634,f[20:26])
   request=self.base+0x2b000;self.write(request,'<I',self.word(10));self.m.mem_write(request+4,f[32:38]);self.m.reg_write(x.UC_X86_REG_RDX,request);start=0x1413e13d0
  else:
   for j,off in enumerate(FIELDS):self.write(gun+off,'<B',self.word(j+1)&255)
   for off,n in ((0x648,18),(0x724,19),(0x4dc,20),(0x548,21)):self.write(gun+off,'<I',self.word(n))
   self.write(gun,'<Q',vt);self.write(vt+0x1d0,'<Q',0x22001f200);self.write(gun+8,'<Q',owner if self.word(29)&1 else 0)
   self.write(gun+0x3d8,'<Q',props);self.write(gun+0x2c0,'<H',self.word(24)&65535);self.write(props+0x134,'<I',self.word(23))
   self.write(props+0x1a,'<BB',self.word(32)&255,self.word(33)&255);self.write(props+0x4f8,'<I',self.word(28))
   obstruction=self.base+0x2b000;self.write(obstruction,'<I',self.word(30));self.write(gun+0x3d0,'<Q',obstruction if self.word(29)&2 else 0)
   self.write(owner+0x94,'<I',self.word(31));self.write(owner+0x58,'<B',self.word(34)&255);self.write(owner+0x1542,'<B',self.word(35)&255)
   aux=self.base+0x2d000;self.write(owner+0xfa0,'<Q',aux if self.word(36) else 0);self.write(aux+0x1d8,'<B',128 if self.word(37) else 0)
   self.write(owner+0x8c,'<H',self.word(38)&65535);self.write(owner+0x3980,'<Q',fm);self.write(fm+0x4458,'<B',self.word(39)&255)
   self.write(owner+0x5418,'<B',self.word(40)&255);self.write(owner+0x3dc8,'<B',self.word(41)&255);self.write(owner+0xcfc,'<I',self.word(43))
   self.map(0x147bbe898,struct.pack('<Q',world));self.write(world+0x3d8,'<Q',props);self.write(props+0x478,'<I',self.word(42))
   self.write(self.sp+0x28,'<I',self.word(26));self.write(self.sp+0x30,'<I',self.word(27));self.write(self.sp+0x38,'<B',int(bool(self.word(29)&8)))
   self.m.reg_write(x.UC_X86_REG_RDX,self.word(22));self.m.reg_write(x.UC_X86_REG_XMM2,self.word(25));start=0x1413e18f0
  self.m.reg_write(x.UC_X86_REG_R9,self.base+0x2e000 if self.word(29)&4 else 0)
  for r,v in ((x.UC_X86_REG_RCX,gun),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(r,v)
  self.m.emu_start(start,self.stop,count=20000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Request instruction budget')
  out=bytearray(128)
  if self.kind:
   struct.pack_into('<4I',out,0,struct.unpack('<I',self.m.mem_read(gun+0x630,4))[0],self.m.mem_read(gun+0x62c,1)[0],self.m.mem_read(gun+0x528,1)[0],1);out[16:22]=self.m.mem_read(gun+0x634,6)
   if self.queue_event:struct.pack_into('<3I',out,92,*self.queue_event)
  else:
   for j,off in enumerate(FIELDS):struct.pack_into('<I',out,j*4,self.m.mem_read(gun+off,1)[0])
   for j,off in enumerate((0x648,0x724,0x4dc,0x548)):out[68+4*j:72+4*j]=self.m.mem_read(gun+off,4)
  struct.pack_into('<I',out,84,len(self.events));out[88:88+len(self.events)]=bytes(self.events)
  return bytes(out)
