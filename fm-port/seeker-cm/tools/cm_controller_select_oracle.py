"""Original paired-selector helper in channel14 with observed request services.

The actual aircraft controller embeds the same channel14 selection; this
fixture executes its generic141485310 counterpart with explicit channel masks.
It does not certify the upstream aircraft release-limit gate or loadout loader.
"""
import hashlib,struct
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from native_oracle import Oracle
RANGES={0x141485310:0x141489846,0x1413e13d0:0x1413e18e3,0x1413ef8f0:0x1413ef8ff,0x1413f0e40:0x1413f0e4f,0x1413f0e50:0x1413f0e5f,0x1413f0ea0:0x1413f0eae,0x14026cc10:0x14026cc16}
class CmControllerSelectOracle(Oracle):
 def __init__(self,repo,binary):
  self.services={0x14144d6d0:1,0x22001f100:2,0x22001f110:3,0x22001f120:4,0x22001f130:5,0x1413e18f0:6,0x146c783f0:7}
  super().__init__(repo,binary);self.hashes={};md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a,e in RANGES.items():
   code=self.pe.read(a,e-a);self.map(a,code);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest()
   for ins in md.disasm(code,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      p=ins.address+ins.size+op.mem.disp;n=max(16,op.size);self.map(p,self.pe.read(p,n) if self.pe.offset(p) is not None else bytes(n))
  self.map(0x146da8458,self.pe.read(0x146da8458,0x238));self.enable=struct.unpack('<Q',self.pe.read(0x146da8458+0xe0,8))[0];self.services[self.enable]=8
  self.map(self.base+0x20000,bytes(0x90000));self.m.hook_add(uc.UC_HOOK_CODE,self.service)
  for a in self.services:self.map(a,b'\xc3')
  self.m.hook_add(uc.UC_HOOK_CODE,self.queue_event,begin=0x1413e13d0,end=0x1413e13d0)
 def guard(self,m,a,size,_):
  if a in self.services or any(lo<=a<hi for lo,hi in RANGES.items()):return
  return super().guard(m,a,size,_)
 def event(self,kind,gun=0,arg=0):
  if len(self.events)>=448:raise ValueError('Bounded selector event capacity')
  self.events.append((kind<<24)|((gun&255)<<16)|(arg&65535))
 def gun_index(self,address):
  index=(address-(self.base+0x40000))//0x1000
  if not(0<=index<8) or address!=self.base+0x40000+index*0x1000:raise ValueError('Unexpected selector gun identity')
  return index
 def queue_event(self,m,a,size,_):
  index=self.gun_index(m.reg_read(x.UC_X86_REG_RCX));p=m.reg_read(x.UC_X86_REG_RDX);n=struct.unpack('<I',m.mem_read(p,4))[0]
  if n>6:raise ValueError('Selector test exceeds inline group domain')
  packed=n
  for j,v in enumerate(bytes(m.mem_read(p+4,n))):packed|=v<<(4+2*j)
  self.event(6,index,packed)
 def service(self,m,a,size,_):
  if a not in self.services:return
  kind=self.services[a];rcx=m.reg_read(x.UC_X86_REG_RCX);rdx=m.reg_read(x.UC_X86_REG_RDX)
  if kind==1:
   index=self.gun_index(rcx);value=(struct.unpack_from('<I',self.fixture,64+index*128+28)[0]>>3)&1;self.event(1,index,value);m.reg_write(x.UC_X86_REG_RAX,value)
  elif kind in (2,3):
   n=rdx if kind==2 else m.reg_read(x.UC_X86_REG_R8)
   if n>512 or n%8:raise ValueError('Selector allocation bound')
   self.event(2,0,n//8);m.reg_write(x.UC_X86_REG_RAX,self.base+0xa3000)
  elif kind==4:self.event(3)
  elif kind==5:
   self.event(4)
   # Original supplied pose provider writes its local position/quaternion
   # outputs; channel14 forwards only its explicit request-list handle here.
   for reg,n in ((x.UC_X86_REG_R8,24),(x.UC_X86_REG_R9,44)):
    destination=m.reg_read(reg)
    if self.base<=destination<self.base+0xb0000:m.mem_write(destination,bytes(n))
  elif kind==6:
   index=self.gun_index(rcx);selected=bytes(m.mem_read(rcx+0x62c,1))[0];self.event(5,index,(rdx&255)|(selected<<8));self.write(rcx+0x528,'<B',rdx&255)
   if m.reg_read(x.UC_X86_REG_XMM2)&0xffffffff:raise ValueError('CM request delay must be zero')
   sp=m.reg_read(x.UC_X86_REG_RSP)
   if bytes(m.mem_read(sp+0x28,4))!=self.fixture[32:36] or bytes(m.mem_read(sp+0x30,4))!=self.fixture[36:40] or bytes(m.mem_read(sp+0x38,1))!=b'\0':raise ValueError('CM request time/force ABI')
  elif kind==7:
   n=m.reg_read(x.UC_X86_REG_R8)
   if n>512:raise ValueError('Selector copy bound')
   if n:m.mem_write(rcx,bytes(m.mem_read(rdx,n)))
   m.reg_write(x.UC_X86_REG_RAX,rcx)
  elif kind==8:self.event(7,self.gun_index(rcx),rdx&255)
  sp=m.reg_read(x.UC_X86_REG_RSP);m.reg_write(x.UC_X86_REG_RIP,struct.unpack('<Q',m.mem_read(sp,8))[0]);m.reg_write(x.UC_X86_REG_RSP,sp+8)
 def evaluate(self,f):
  if len(f)!=1088:raise ValueError('Selector wire')
  self.fixture=f;self.events=[];word=lambda n:struct.unpack_from('<I',f,n)[0];count=word(0)
  if count>8:raise ValueError('Selector gun bound')
  controller,parent,fm,weapons,groups,gunlist=(self.base+n for n in (0x20000,0x22000,0x26000,0x30000,0x32000,0x34000));self.m.mem_write(self.base+0x20000,bytes(0x90000))
  self.write(controller+0x248,'<Q',parent);self.write(parent+0x10c0,'<Q',weapons);self.write(parent+0xd08,'<Q',fm);self.write(parent+0x3228,'<Q',fm);self.write(weapons+0x338,'<2Q',groups,groups+16*24);self.write(groups+14*24,'<QI',gunlist,count);self.write(fm+0x3394,'<B',255);self.write(fm+0x3628,'<B',word(12)&255);self.m.mem_write(fm+0x2b64,f[24:28]);flags=word(16);self.write(fm+0x7da8,'<B',int(bool(flags&4)));self.write(parent+0x58,'<B',1)
  self.write(parent+0x50,'<Q',self.base+0xa4000);self.write(self.base+0xa4088,'<Q',0x22001f130)
  self.map(0x147b96d30,struct.pack('<Q',self.base+0xa1000 if flags&2 else 0));world=self.base+0xa5000;mode=self.base+0xa6000;self.map(0x147bbe898,struct.pack('<Q',world));self.write(world+0x400,'<Q',mode);self.write(mode+0xcfe,'<B',int(bool(word(40))));self.map(0x147bbde80,struct.pack('<Q',self.base+0xa7000));self.write(self.base+0xa7035,'<B',flags&1);self.write(self.base+0xa7372,'<2B',word(20)&255,int(bool(flags&16)));self.write(self.base+0xa748c,'<B',int(bool(flags&8)))
  if word(40):
   self.write(controller+0x2e8,'<Q',self.base+0xa8000);self.write(controller+0x2f8,'<I',1);self.write(self.base+0xa8000,'<Q',self.base+0xa8100);self.write(self.base+0xa8010,'<I',1);self.write(self.base+0xa8100,'<Q',self.base+0xa8200);self.write(self.base+0xa8210,'<I',13)
  for i in range(8):
   at=64+i*128;gun=self.base+0x40000+i*0x1000;params=self.base+0x50000+i*0x1000;owner=self.base+0x60000+i*0x4000;aux=self.base+0x85000+i*0x1000;pylon=self.base+0x90000+i*0x1000
   self.write(gunlist+i*8,'<Q',gun if word(at) else 0);self.write(gun,'<Q',0x146da8458);self.write(gun+8,'<Q',owner);self.write(gun+0x14,'<I',14);self.write(gun+0x3d8,'<Q',params);self.write(gun+0x62c,'<B',word(at+8)&255);self.write(gun+0x528,'<B',word(at+12)&255);self.write(gun+0x2c0,'<h',struct.unpack_from('<i',f,at+24)[0]);self.m.mem_write(gun+0x634,b'\xa5'*6);self.write(params+0x1a,'<2B',word(at+16),word(at+20));self.write(params+0xa8,'<I',word(at+4));pflags=word(at+28);self.write(params+0x4c8,'<3B',pflags&1,(pflags>>1)&1,(pflags>>2)&1);self.m.mem_write(params+0x4cc,f[at+32:at+36]);self.m.mem_write(gun+0x298,f[at+36:at+44]);self.write(gun+0x2e2,'<B',word(at+44));self.write(gun+0x2e4,'<B',word(at+48));self.write(gun+0x2a4,'<h',struct.unpack_from('<i',f,at+52)[0]);self.write(owner+0x1098,'<Q',pylon if word(at+56)&1 else 0);self.write(pylon+0x690,'<Q',pylon+0x800);self.write(pylon+0x698,'<I',1);self.write(pylon+0x800,'<h',0 if word(at+56)&2 else 1)
   owner_flags=word(at+60);self.write(owner+0x90,'<I',0x100 if owner_flags&4 else 0);self.write(owner+0x94,'<I',0x8001 if owner_flags&8 else 0);self.write(owner+0x3258,'<I',int(bool(owner_flags&16)));self.write(owner+0xf98,'<Q',aux if owner_flags&1 else 0);self.write(aux+0x1d8,'<B',0x80 if owner_flags&2 else 0)
   for j in range(4):self.m.mem_write(params+0x134+j*0xa0,f[at+64+j*12:at+68+j*12]);self.m.mem_write(params+0x13c+j*0xa0,f[at+68+j*12:at+76+j*12])
  self.write(self.base+0xaf058,'<Q',self.base+0xae000);self.m.mem_write(self.base+0xae000,struct.pack('<Q',self.base+0xad000)*512);self.write(self.base+0xad008,'<B',1);self.write(self.base+0xad160,'<Q',self.base+0xac000);self.write(self.base+0xac000,'<Q',self.base+0xab000);self.write(self.base+0xab018,'<Q',0x22001f100);self.write(self.base+0xab038,'<2Q',0x22001f110,0x22001f120);self.m.reg_write(x.UC_X86_REG_GS_BASE,self.base+0xaf000)
  self.m.mem_write(self.sp,bytes(256));self.write(self.sp,'<Q',self.stop);self.write(self.sp+0x28,'<B',0);self.write(self.sp+0x30,'<I',word(4)|word(8));self.write(self.sp+0x38,'<Q',parent)
  for r,v in ((x.UC_X86_REG_RCX,controller),(x.UC_X86_REG_XMM1,word(32)),(x.UC_X86_REG_XMM2,word(36)),(x.UC_X86_REG_R9,14),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(r,v)
  self.m.emu_start(0x141485310,self.stop,count=500000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Selector instruction budget')
  result=bytearray(2048);struct.pack_into('<I',result,0,len(self.events))
  for i in range(8):
   gun=self.base+0x40000+i*0x1000;at=16+i*24;pending=bytes(self.m.mem_read(gun+0x528,1))[0];selected=bytes(self.m.mem_read(gun+0x62c,1))[0];queue=struct.unpack('<I',self.m.mem_read(gun+0x630,4))[0];struct.pack_into('<3I',result,at,pending,selected,queue);result[at+12:at+18]=self.m.mem_read(gun+0x634,6)
  for j,event in enumerate(self.events):struct.pack_into('<I',result,256+j*4,event)
  return bytes(result)
