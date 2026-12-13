import struct,hashlib
import capstone as cs
from unicorn import x86_const as x
import unicorn as uc
from frame_oracle import FrameOracle
START,END=0x14414c470,0x144150e7e
class ObservationOracle(FrameOracle):
 def __init__(self,repo,binary):
  self.services={0x1405fb4f0,0x144150e80,0x146bf1478,0x22001f318,0x22001f440}
  super().__init__(repo,binary);code=self.pe.read(START,END-START);self.map(START,code);self.hashes[hex(START)]=hashlib.sha256(code).hexdigest()
  md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for ins in md.disasm(code,START):
   for op in ins.operands:
    if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
     a=ins.address+ins.size+op.mem.disp;n=max(op.size,16);self.map(a,self.pe.read(a,n) if self.pe.offset(a) is not None else bytes(n))
  for address in self.services:self.map(address,b'\xc3')
  self.map(0x147bcced0,bytes(8));self.map(0x147b64024,bytes(4));self.map(0x14805f064,bytes(4));self.map(0x147b2466e,b'\x01');self.map(0x147b2466c,b'\x01');self.map(0x147b2467c,b'\x00');self.map(0x147b24684,struct.pack('<f',.0003045864577870816))
  self.m.reg_write(x.UC_X86_REG_GS_BASE,self.base+0x15000);self.write(self.base+0x15058,'<Q',self.base+0x15100);self.write(self.base+0x15100,'<Q',self.base+0x16000)
  self.write(self.base+0x16004,'<I',0x7fffffff);self.m.mem_write(self.base+0x16008,b'\x01');self.write(self.base+0x16160,'<Q',self.base+0x12000)
  self.write(self.base+0x12000,'<Q',self.base+0x12100);self.write(self.base+0x12140,'<Q',0x22001f440)
  self.write(self.base+0x11018,'<Q',0x22001f318);self.m.hook_add(uc.UC_HOOK_CODE,self.service)
 def guard(self,m,address,size,_):
  if address in self.services or START<=address<END:return
  return super().guard(m,address,size,_)
 def ptr(self,a):return struct.unpack('<Q',self.m.mem_read(a,8))[0]
 def service(self,m,address,size,_):
  if address not in self.services:return
  sp=m.reg_read(x.UC_X86_REG_RSP);answer=0
  if address==0x1405fb4f0:
   self.queries+=1;out=self.ptr(sp+0x58);n=struct.unpack_from('<I',self.fixture,344)[0]
   for i in range(n):self.write(self.base+0x13000+i*8,'<Q',self.base+0x8000+i*0x100)
   self.write(out,'<QII',self.base+0x13000,n,n);answer=bool(n)
  elif address==0x144150e80:
   index=(m.reg_read(x.UC_X86_REG_R9)-self.base-0x8000)//0x100;self.samples+=1
   row=self.fixture[348+index*48:396+index*48]
   for off,data in ((0x50,row[4:16]),(0x58,row[16:20]),(0x60,row[20:24]),(0x68,row[24:28]),(0x70,row[40:44]),(0x78,row[28:40])):m.mem_write(self.ptr(sp+off),data)
   answer=struct.unpack_from('<I',row)[0]
  elif address==0x22001f318:
   index=(m.reg_read(x.UC_X86_REG_RCX)-self.base-0x8000)//0x100;self.ids+=1;answer=struct.unpack_from('<I',self.fixture,392+index*48)[0]
  else:self.frees+=1
  m.reg_write(x.UC_X86_REG_RAX,int(answer));m.reg_write(x.UC_X86_REG_RIP,self.ptr(sp));m.reg_write(x.UC_X86_REG_RSP,sp+8)
 def evaluate_observation(self,fixture):
  self.fixture=fixture;self.queries=self.samples=self.ids=self.frees=0
  props,state,body,out,context,part=(self.base+n for n in (0x1000,0x2000,0x3000,0x4000,0x5000,0x6000))
  self.m.mem_write(props,fixture[:184]);self.m.mem_write(state,fixture[184:288]);self.write(state,'<Q',props)
  self.m.mem_write(body,fixture[288:332]);self.m.mem_write(out,bytes(200));self.m.mem_write(context,bytes(64));self.m.mem_write(part,fixture[340:341])
  for i in range(16):self.write(self.base+0x8000+i*0x100,'<Q',self.base+0x11000)
  self.m.mem_write(self.sp,bytes(0x100));self.write(self.sp,'<Q',self.stop);self.m.mem_write(self.sp+0x28,fixture[336:337])
  for off,p in ((0x40,part),(0x48,out),(0x50,out+12),(0x58,out+28),(0x60,out+32),(0x68,out+16)):self.write(self.sp+off,'<Q',p)
  for reg,v in ((x.UC_X86_REG_RCX,state),(x.UC_X86_REG_RDX,context),(x.UC_X86_REG_R8,body),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80),(x.UC_X86_REG_XMM3,struct.unpack_from('<I',fixture,332)[0])):self.m.reg_write(reg,v)
  self.m.emu_start(START,self.stop,count=500000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Original instruction budget')
  image=bytearray(self.m.mem_read(state,104))
  if struct.unpack_from('<Q',image)[0]!=props:raise ValueError('Property reference changed')
  image[:8]=fixture[184:192] # canonical property identity after checking native preservation
  return bytes(image)+struct.pack('<iI',struct.unpack('<b',self.m.mem_read(part,1))[0],self.m.reg_read(x.UC_X86_REG_RAX)&255)+bytes(self.m.mem_read(out,100))
