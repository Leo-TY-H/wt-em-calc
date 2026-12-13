"""Original current optical band/subpart/visibility function with explicit services."""
import hashlib,struct
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from native_oracle import Oracle

START,END=0x144150e80,0x14415186e
class BandOracle(Oracle):
 def __init__(self,repo,binary):
  self.services={0x14414ba40,0x144153f10,0x1413d97b0,0x1405f4770,0x22001f100}
  super().__init__(repo,binary)
  self.code=self.pe.read(START,END-START);self.map(START,self.code)
  md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for ins in md.disasm(self.code,START):
   for op in ins.operands:
    if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
     a=ins.address+ins.size+op.mem.disp;n=max(op.size,16);self.map(a,self.pe.read(a,n) if self.pe.offset(a) is not None else bytes(n))
  for address in self.services:self.map(address,b'\xc3')
  self.m.hook_add(uc.UC_HOOK_CODE,self.service)
 def guard(self,m,address,size,_):
  if address in self.services or START<=address<END:return
  return super().guard(m,address,size,_)
 def reg(self,n):return self.m.reg_read(getattr(x,'UC_X86_REG_'+n))
 def ptr(self,a):return struct.unpack('<Q',self.m.mem_read(a,8))[0]
 def trace(self,data):
  for b in data:self.digest=((self.digest^b)*1099511628211)&0xffffffffffffffff
 def service(self,m,address,size,_):
  if address not in self.services:return
  sp=self.reg('RSP');self.trace(struct.pack('<I',{0x14414ba40:1,0x22001f100:2,0x144153f10:3,0x1413d97b0:4,0x1405f4770:5}[address]))
  if address==0x14414ba40:
   self.trace(bytes(m.mem_read(sp+0x38,4))+bytes(m.mem_read(sp+0x40,4))+bytes(m.mem_read(sp+0x48,4))+bytes(m.mem_read(sp+0x28,4))+bytes(m.mem_read(sp+0x30,4)))
   i=self.counters[0];self.counters[0]+=1;row=self.fixture[172+i*40:212+i*40]
   for off,data in ((0x50,row[4:16]),(0x58,row[16:20]),(0x60,row[20:24]),(0x68,row[24:28]),(0x70,row[28:40])):m.mem_write(self.ptr(sp+off),data)
   answer=struct.unpack_from('<I',row)[0]
  elif address==0x22001f100:self.counters[1]+=1;answer=struct.unpack_from('<I',self.fixture,636)[0]
  elif address==0x144153f10:
   i=self.reg('R9')&0xffffffff;self.trace(struct.pack('<II',i,self.reg('XMM2')&0xffffffff));self.counters[2]+=1
   v=self.fixture[572+i*16:588+i*16];m.mem_write(self.ptr(sp+0x28),v[:12]);m.mem_write(self.ptr(sp+0x30),v[12:]);answer=0
  elif address==0x1413d97b0:
   self.trace(bytes(m.mem_read(self.reg('RCX'),12))+bytes(m.mem_read(self.reg('RDX'),12))+struct.pack('<I',self.reg('XMM2')&0xffffffff)+bytes(m.mem_read(self.ptr(sp+0x38),4)))
   i=self.counters[3];self.counters[3]+=1;answer=(struct.unpack_from('<I',self.fixture,640)[0]>>(i&31))&1
  else:
   self.trace(bytes(m.mem_read(self.reg('RCX'),12))+bytes(m.mem_read(self.reg('RDX'),12))+struct.pack('<II',self.reg('XMM2')&0xffffffff,self.reg('R9')&0xffffffff));self.counters[4]+=1;answer=struct.unpack_from('<I',self.fixture,644)[0]
  m.reg_write(x.UC_X86_REG_RAX,answer);m.reg_write(x.UC_X86_REG_RIP,self.ptr(sp));m.reg_write(x.UC_X86_REG_RSP,sp+8)
 def evaluate_band(self,fixture):
  self.fixture=fixture;self.digest=14695981039346656037;self.counters=[0]*5
  props,frame,obj,cache,part,output=(self.base+n for n in (0x1000,0x9000,0x8000,0xa000,0xa100,0xb000))
  self.m.mem_write(props,bytes(0x100));self.write(props,'<I',struct.unpack_from('<I',fixture,48)[0]);self.m.mem_write(props+4,fixture[:40]);self.m.mem_write(props+0x48,fixture[40:44]);self.m.mem_write(props+0x30,fixture[44:48]);self.m.mem_write(props+0x4c,fixture[56:57]);self.map(0x14805f0e0,fixture[52:56]);self.map(0x147b2982c,struct.pack('<f',.01));self.map(0x14805f068,bytes(4))
  self.m.mem_write(frame,fixture[60:108]);self.write(obj,'<Q',obj+0x100);self.write(obj+0x158,'<Q',0x22001f100)
  self.m.mem_write(cache,fixture[124:132]);self.m.mem_write(part,fixture[120:121]);self.m.mem_write(output,fixture[132:172])
  self.m.mem_write(self.sp,bytes(0x100));self.write(self.sp,'<Q',self.stop)
  for off,data in ((0x28,fixture[116:117]),(0x38,fixture[108:112]),(0x40,fixture[112:116])):self.m.mem_write(self.sp+off,data)
  for off,p in ((0x30,part),(0x48,cache),(0x50,output),(0x58,output+12),(0x60,output+16),(0x68,output+20),(0x70,output+36),(0x78,output+24)):self.write(self.sp+off,'<Q',p)
  for reg,value in ((x.UC_X86_REG_RCX,self.base+0xc000),(x.UC_X86_REG_RDX,props),(x.UC_X86_REG_R8,frame),(x.UC_X86_REG_R9,obj),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(reg,value)
  self.m.emu_start(START,self.stop,count=100000)
  if self.reg('RIP')!=self.stop:raise ValueError('Original instruction budget exhausted')
  return struct.pack('<Ii',self.reg('RAX')&255,struct.unpack('<b',self.m.mem_read(part,1))[0])+bytes(self.m.mem_read(cache,8))+bytes(self.m.mem_read(output,40))+struct.pack('<Q5I',self.digest,*self.counters)
