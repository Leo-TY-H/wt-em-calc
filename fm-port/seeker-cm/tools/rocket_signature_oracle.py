"""Execute current unguided Rocket signature wrapper, motor and common provider.

Only the optional attached source is supplied. It has an explicit 60-byte
record. Original current motor, age-envelope and common signature code execute.
"""
import hashlib,struct
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from native_oracle import Oracle
RANGES={0x1414158e0:0x141415e47,0x143883000:0x143883279,0x143c3fe00:0x143c4037c}
EVENTS={0x143883000:1,0x1438824a0:2,0x143c3fe00:3,0x22001f200:4}
class RocketSignatureOracle(Oracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary);self.map(self.base+0x20000,bytes(0x20000));self.hashes={}
  md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a,e in RANGES.items():
   data=self.pe.read(a,e-a);self.map(a,data);self.hashes[hex(a)]=hashlib.sha256(data).hexdigest()
   for ins in md.disasm(data,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      addr=ins.address+ins.size+op.mem.disp;n=max(16,op.size);self.map(addr,self.pe.read(addr,n) if self.pe.offset(addr) is not None else bytes(n))
  self.map(0x22001f200,b'\xc3')
  for a in EVENTS:self.m.hook_add(uc.UC_HOOK_CODE,self.event,begin=a,end=a)
  self.m.hook_add(uc.UC_HOOK_CODE,self.motor_return,begin=0x143c4031c,end=0x143c4031c)
 def guard(self,m,a,size,_):
  if a==0x22001f200 or any(lo<=a<hi for lo,hi in RANGES.items()):return
  return super().guard(m,a,size,_)
 def event(self,m,a,size,_):
  self.events.append(EVENTS[a])
  if a==0x143c3fe00:
   sp=m.reg_read(x.UC_X86_REG_RSP);self.motor_pointers=struct.unpack('<3Q',m.mem_read(sp+0x30,24))
  if a==0x22001f200:
   m.mem_write(m.reg_read(x.UC_X86_REG_RDX),self.fixture[1412:1472])
   if m.reg_read(x.UC_X86_REG_R9)&0xffffffff!=struct.unpack_from('<I',self.fixture,472)[0]:raise ValueError('Attached-source family')
   sp=m.reg_read(x.UC_X86_REG_RSP);m.reg_write(x.UC_X86_REG_RIP,struct.unpack('<Q',m.mem_read(sp,8))[0]);m.reg_write(x.UC_X86_REG_RSP,sp+8)
 def motor_return(self,m,a,size,_):self.motor_result=b''.join(bytes(m.mem_read(p,4)) for p in self.motor_pointers)
 def evaluate_rocket(self,f):
  if len(f)!=1472:raise ValueError('Rocket fixture size')
  self.fixture=f;self.events=[];self.motor_result=bytes(12);word=lambda n:struct.unpack_from('<I',f,n)[0]
  source=self.base+0x20000;props=self.base+0x22000;record=self.base+0x24000;direction=self.base+0x25000;world=self.base+0x26000;extra=self.base+0x27000;vt=self.base+0x28000;motor=props+0x670
  self.m.mem_write(self.base+0x20000,bytes(0x20000));self.m.mem_write(self.sp,bytes(0x100));self.write(self.sp,'<Q',self.stop)
  self.write(source+0x750,'<Q',props);self.write(motor,'<I',word(36));self.m.mem_write(motor+8,f[56:472]);self.m.mem_write(source+0x284,f[40:56])
  for j in range(word(36)):
   count=word(56+j*104+8)
   if count>4:raise ValueError('Motor stage domain')
   for k in range(count):
    if struct.unpack_from('<i',f,56+j*104+12+k*20+16)[0]>=0:raise ValueError('Jet service outside ordinary motor scope')
  if word(0)==0:
   for r,v in ((x.UC_X86_REG_RCX,motor),(x.UC_X86_REG_XMM1,0),(x.UC_X86_REG_XMM2,0),(x.UC_X86_REG_R9,source+0x284)):self.m.reg_write(r,v)
   self.write(self.sp+0x28,'<Q',source+0x3c4);self.write(self.sp+0x30,'<3Q',record+60,record+64,record+68);start=0x143c3fe00
  else:
   q=f[472:572];family,mask,own=struct.unpack_from('<3I',q);p=f[572:1412]
   if struct.unpack_from('<I',q,68)[0]:raise ValueError('Thermal extension supplied separately')
   self.m.mem_write(props+0x2b8,p);self.write(source+0x14b,'<B',f[28]);self.write(props+0x8e,'<B',f[29]);self.write(props+0xbc,'<BB',f[30],0);self.write(props+0x11c,'<B',f[31]);self.write(props+0xc8,'<B',f[32])
   self.map(0x147bbde80,struct.pack('<Q',world));self.write(world+0x35,'<B',1);self.map(0x147b2984c,f[16:20]);self.map(0x14805f0dc,f[20:24]);self.map(0x147b27880,f[24:28])
   self.m.mem_write(source+0x384,f[8:12]);self.m.mem_write(source+0x374,f[12:16]);self.m.mem_write(source+0x150,q[36:40]);self.m.mem_write(source+0x180,q[40:44]);self.m.mem_write(source+0x260,q[44:56]);self.m.mem_write(direction,q[24:36])
   self.write(source+0x6b8,'<Q',extra if f[33] else 0);self.write(extra,'<Q',vt);self.write(vt+0x40,'<Q',0x22001f200)
   for a,offset in ((0x14805f084,56),(0x14805f0d8,60),(0x14805f15c,64),(0x14805f0e8,68),
       (0x14805f07c,72),(0x14805f0a4,76),(0x14805f150,80),(0x14805f154,84),(0x14805f158,88),(0x147b27878,92),(0x147b2787c,96)):self.map(a,q[offset:offset+4])
   self.write(self.sp+0x28,'<I',mask);self.m.mem_write(self.sp+0x30,q[16:20]);self.write(self.sp+0x38,'<Q',direction);self.m.mem_write(self.sp+0x50,f[4:8])
   for r,v in ((x.UC_X86_REG_RCX,source),(x.UC_X86_REG_RDX,record),(x.UC_X86_REG_R8,0),(x.UC_X86_REG_R9,family)):self.m.reg_write(r,v)
   start=0x1414158e0
  self.m.reg_write(x.UC_X86_REG_RSP,self.sp);self.m.reg_write(x.UC_X86_REG_MXCSR,0x1f80);self.m.emu_start(start,self.stop,count=30000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Rocket signature instruction budget')
  code=0
  for event in self.events:code=(code<<4)|event
  return bytes(self.m.mem_read(record,60))+self.motor_result+struct.pack('<3I',code,len(self.events),0)
