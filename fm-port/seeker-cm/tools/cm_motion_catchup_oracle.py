"""Full native fixed-step/history scheduler with observed motion child service."""
import hashlib,struct
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from native_oracle import Oracle
RANGE=(0x1414242e0,0x141424600)
POSITION_RANGE=(0x141424910,0x141424c3e)
INTERPOLATION_RANGE=(0x143459340,0x1434597c1)
ACOS_RANGE=(0x146c714f4,0x146c71720)
class CmMotionCatchupOracle(Oracle):
 def __init__(self,repo,binary):
  self.services={0x144103ae0:1,0x22001f100:2,0x22001f110:3,0x141424600:4,0x146c6fc60:5,0x146c2e810:6};super().__init__(repo,binary);self.math=None;self.hashes={};md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True;a,e=RANGE;code=self.pe.read(a,e-a);self.map(a,code);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest()
  for ins in md.disasm(code,a):
   for op in ins.operands:
    if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
     p=ins.address+ins.size+op.mem.disp;n=max(16,op.size);self.map(p,self.pe.read(p,n) if self.pe.offset(p) is not None else bytes(n))
  a,e=POSITION_RANGE;code=self.pe.read(a,e-a);self.map(a,code);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest()
  for ins in md.disasm(code,a):
   for op in ins.operands:
    if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
     p=ins.address+ins.size+op.mem.disp;n=max(16,op.size);self.map(p,self.pe.read(p,n) if self.pe.offset(p) is not None else bytes(n))
  self.map(self.base+0x20000,bytes(0x14000));self.m.hook_add(uc.UC_HOOK_CODE,self.service)
  for a,e in (INTERPOLATION_RANGE,ACOS_RANGE):
   code=self.pe.read(a,e-a);self.map(a,code);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest()
   for ins in md.disasm(code,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      p=ins.address+ins.size+op.mem.disp;n=max(16,op.size);self.map(p,self.pe.read(p,n) if self.pe.offset(p) is not None else bytes(n))
  for a in self.services:self.map(a,b'\xc3')
 def guard(self,m,a,size,_):
  if a in self.services or any(lo<=a<hi for lo,hi in (RANGE,POSITION_RANGE,INTERPOLATION_RANGE,ACOS_RANGE)):return
  return super().guard(m,a,size,_)
 def service(self,m,a,size,_):
  if a not in self.services:return
  kind=self.services[a];word=lambda n:struct.unpack_from('<I',self.fixture,n)[0]
  if kind>=5:
   if kind==5:
    if self.math is None:
     from native_power_windows import NativePower
     self.math=NativePower(self.pe)
    value=struct.unpack('<f',struct.pack('<I',m.reg_read(x.UC_X86_REG_XMM0)&0xffffffff))[0];value=self.math.scalar('sin',value,word(32));m.reg_write(x.UC_X86_REG_XMM0,struct.unpack('<I',struct.pack('<f',value))[0])
   elif m.reg_read(x.UC_X86_REG_RCX)!=0x20:raise ValueError('Unexpected acos status service')
   sp=m.reg_read(x.UC_X86_REG_RSP);m.reg_write(x.UC_X86_REG_RIP,struct.unpack('<Q',m.mem_read(sp,8))[0]);m.reg_write(x.UC_X86_REG_RSP,sp+8);return
  self.hash=(self.hash*33+kind)&0xffffffff;self.counts[kind]+=1
  if kind==1:self.warning=struct.unpack('<d',m.mem_read(m.reg_read(x.UC_X86_REG_R8)+8,8))[0]
  elif kind==2:m.reg_write(x.UC_X86_REG_RAX,0 if word(12)&2 or (word(24) and self.counts[2]>=word(24)) else self.base+0x28000)
  elif kind==3:
   body=m.reg_read(x.UC_X86_REG_RDX);sp=m.reg_read(x.UC_X86_REG_RSP)
   if bytes(m.mem_read(sp+0x28,1))!=b'\x01':raise ValueError('Motion child flag')
   target,step=[struct.unpack('<f',struct.pack('<I',m.reg_read(r)&0xffffffff))[0] for r in (x.UC_X86_REG_XMM2,x.UC_X86_REG_XMM3)]
   old=struct.unpack('<f',m.mem_read(body+0x34,4))[0];f32=lambda v:struct.unpack('<f',struct.pack('<f',v))[0]
   if struct.pack('<f',target)!=struct.pack('<f',f32(old+step)):raise ValueError('Motion child time argument')
   seed=struct.unpack('<I',m.mem_read(body+0x38,4))[0];self.write(body+0x38,'<I',(seed+0x12345)&0xffffffff)
   pos=struct.unpack('<f',m.mem_read(body,4))[0];speed=struct.unpack('<f',m.mem_read(body+0x1c,4))[0];self.write(body,'<f',f32(pos+f32(speed*step)))
   if word(12)&8:m.mem_write(body+0x20,self.fixture[16:20])
   continued=not(word(12)&4)
   if continued:self.write(body+0x34,'<f',target)
   m.reg_write(x.UC_X86_REG_RAX,int(continued))
  else:self.target,self.elapsed=[struct.unpack('<f',struct.pack('<I',m.reg_read(r)&0xffffffff))[0] for r in (x.UC_X86_REG_XMM1,x.UC_X86_REG_XMM2)]
  sp=m.reg_read(x.UC_X86_REG_RSP);m.reg_write(x.UC_X86_REG_RIP,struct.unpack('<Q',m.mem_read(sp,8))[0]);m.reg_write(x.UC_X86_REG_RSP,sp+8)
 def evaluate(self,f):
  if len(f)!=288:raise ValueError('Catchup wire')
  self.fixture=f;self.hash=0;self.counts=[0]*5;self.warning=self.target=self.elapsed=0.;word=lambda n:struct.unpack_from('<I',f,n)[0];body,world,physics,config=self.base+0x20000,self.base+0x22000,self.base+0x24000,self.base+0x26000
  self.m.mem_write(body,bytes(0x14000));self.write(body,'<Q',self.base+0x2a000);self.write(self.base+0x2a1b0,'<Q',0x22001f100);self.write(self.base+0x2a118,'<Q',0x22001f110)
  self.m.mem_write(body+0x244,f[40:164]);self.m.mem_write(body+0x1c8,f[164:288]);self.write(body+0x3d8,'<Q',physics if word(12)&1 else 0);self.m.mem_write(physics+0x3b0,f[4:8])
  self.map(0x147bbe898,struct.pack('<Q',world));self.write(world+0x678,'<Q',self.base+0x2b000);self.write(self.base+0x2b0c5,'<B',int(bool(word(12)&16)));self.map(0x147bc0780,struct.pack('<Q',config));self.m.mem_write(config+0x1d84,f[8:12]);self.m.mem_write(self.sp,bytes(256));self.write(self.sp,'<Q',self.stop)
  if word(28)==2:
   out=self.base+0x30000;self.m.mem_write(out,b'\xa5'*124)
   for r,v in ((x.UC_X86_REG_RCX,out),(x.UC_X86_REG_RDX,body+0x244),(x.UC_X86_REG_R8,body+0x1c8),(x.UC_X86_REG_XMM3,word(0)),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(r,v)
   self.m.emu_start(INTERPOLATION_RANGE[0],self.stop,count=20000)
   if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Body interpolation instruction budget')
   return bytes(self.m.mem_read(out,124))+bytes(164)
  if word(28)==1:
   out=self.base+0x30000;self.write(self.sp+0x28,'<Q',body+0x1c8+28);self.m.mem_write(self.sp+0x30,f[4:8]);self.m.mem_write(self.sp+0x38,f[:4])
   for r,v in ((x.UC_X86_REG_RCX,out),(x.UC_X86_REG_RDX,body+0x244),(x.UC_X86_REG_R8,body+0x244+28),(x.UC_X86_REG_R9,body+0x1c8),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(r,v)
   self.m.emu_start(POSITION_RANGE[0],self.stop,count=10000)
   if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Visual position instruction budget')
   return bytes(self.m.mem_read(out,12))+bytes(276)
  for r,v in ((x.UC_X86_REG_RCX,body),(x.UC_X86_REG_XMM1,word(0)),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(r,v)
  self.m.emu_start(RANGE[0],self.stop,count=30000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Catchup instruction budget')
  result=bytearray(288);warning=bytes(self.m.mem_read(self.base+0x2b0c5,1))[0];struct.pack_into('<4I2fd',result,0,warning,self.counts[2],self.counts[3],self.counts[4],self.target,self.elapsed,self.warning);result[32:156]=self.m.mem_read(body+0x244,124);result[156:280]=self.m.mem_read(body+0x1c8,124);struct.pack_into('<I',result,280,self.hash);return bytes(result)
