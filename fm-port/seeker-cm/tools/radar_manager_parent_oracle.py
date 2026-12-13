"""Full current radar parent, supplied child results, exact control-call trace."""
import hashlib,struct
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from designation_oracle import DesignationOracle
RANGES={0x145524c20:0x145526153,0x14550fba0:0x14550fc35}
class RadarParentOracle(DesignationOracle):
 def __init__(self,repo,binary):
  self.parent_services={0x22001f340:1,0x1455218d0:2,0x22001f368:3,0x22001f380:4,0x14550ab90:5,0x14550b4f0:6,0x1441585e0:7,0x14550c180:8,0x14550e570:9,0x14550f630:10};super().__init__(repo,binary);md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a,e in RANGES.items():
   bounds=self.pe.function(a)
   if bounds and bounds!=(a,e):raise ValueError('Radar parent/helper boundary changed')
   code=self.pe.read(a,e-a);self.map(a,code);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest()
   for ins in md.disasm(code,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      at=ins.address+ins.size+op.mem.disp;n=max(16,op.size);self.map(at,self.pe.read(at,n) if self.pe.offset(at) is not None else bytes(n))
  self.map(0x1473d4948,self.pe.read(0x1473d4948,20))
  for address in self.parent_services:self.map(address,b'\xc3')
  # FiniteOracle already installs the polymorphic global service hook.
 def guard(self,m,address,size,_):
  if address in self.parent_services or any(a<=address<e for a,e in RANGES.items()):return
  return super().guard(m,address,size,_)
 def ptr(self,address):return struct.unpack('<Q',self.m.mem_read(address,8))[0]
 def trace(self,data):
  for byte in data:self.digest=((self.digest^byte)*1099511628211)&0xffffffffffffffff
 def service(self,m,address,size,_):
  if address not in self.parent_services:return super().service(m,address,size,_)
  kind=self.parent_services[address];self.calls[str(kind)]=self.calls.get(str(kind),0)+1;self.trace(struct.pack('<I',kind));sp=m.reg_read(x.UC_X86_REG_RSP);f=self.fixture;r=lambda name:m.reg_read(getattr(x,'UC_X86_REG_'+name));field=lambda offset,n:bytes(m.mem_read(self.ptr(sp+offset),n));scalar=lambda name:struct.pack('<I',r(name)&0xffffffff);answer=0
  if kind==1:answer=struct.unpack_from('<I',f,2020)[0]
  elif kind==2:self.trace(bytes(m.mem_read(r('RDX'),1184))+bytes(m.mem_read(r('R8'),44))+scalar('XMM3')+bytes(m.mem_read(sp+0x28,1)));m.mem_write(self.ptr(sp+0x30),f[2088:2152])
  elif kind==3:answer=self.base+0xa000;m.mem_write(answer,f[2024:2064])
  elif kind==4:m.mem_write(r('RDX'),f[2064:2088])
  elif kind==5:
   self.trace(bytes(m.mem_read(r('R8'),44))+bytes(m.mem_read(r('RCX'),12))+bytes(m.mem_read(r('RDX'),12))+field(0x28,12)+field(0x30,12)+scalar('XMM3'))
   for at,data in ((0x38,f[2156:2168]),(0x40,f[2168:2180]),(0x48,f[2180:2184]),(0x50,f[2184:2188])):m.mem_write(self.ptr(sp+at),data)
   answer=f[2152]
  elif kind==6:
   state=r('RCX');view=r('RDX');count=struct.unpack('<I',m.mem_read(view+8,4))[0]
   if count>4:raise ValueError('Radar parent record bound')
   self.trace(bytes(m.mem_read(self.ptr(state),20))+bytes(m.mem_read(state+8,44))+bytes(m.mem_read(view+16,40))+struct.pack('<I',count)+bytes(m.mem_read(self.ptr(view),count*80)))
   self.trace(bytes(m.mem_read(r('R8'),12))+bytes(m.mem_read(r('R9'),16))+field(0x28,12)+field(0x38,12)+field(0x40,12)+bytes([m.mem_read(sp+at,1)[0] for at in (0x30,0x48,0x60)])+bytes(m.mem_read(sp+0x50,4))+bytes(m.mem_read(sp+0x58,4))+field(0x68,12)+field(0x70,12)+b''.join(bytes(m.mem_read(sp+at,4)) for at in (0x78,0x80,0x88,0x90,0x98))+f[2516:2520])
   m.mem_write(state+8,f[2188:2232]);m.mem_write(self.ptr(sp+0xa0),f[2232:2240]);m.mem_write(self.ptr(sp+0xa8),f[2240:2252])
  elif kind==7:
   state=r('RCX');source=bytearray(field(0x28,64));source[1:4]=bytes(3)
   self.trace(bytes(m.mem_read(state,88))+field(0x30,44)+field(0x38,44)+scalar('R8')+bytes(m.mem_read(r('R9'),48))+bytes(source)+bytes(m.mem_read(sp+0x48,4))+bytes(m.mem_read(sp+0x40,4))+bytes(m.mem_read(sp+0x50,1))+bytes(m.mem_read(sp+0x58,4)))
   m.mem_write(state,f[2252:2340]);m.mem_write(self.ptr(sp+0x60),f[2360:2361]);m.mem_write(self.ptr(sp+0x68),f[2340:2348]);m.mem_write(self.ptr(sp+0x70),f[2348:2360]);m.mem_write(self.ptr(sp+0x78),f[2364:2368]);m.mem_write(self.ptr(sp+0x80),f[2368:2436])
  elif kind==8:
   self.trace(scalar('XMM1')+scalar('XMM2')+field(0x28,16)+bytes(m.mem_read(r('R9'),12))+field(0x30,8)+bytes(m.mem_read(sp+0x38,4))+bytes(m.mem_read(sp+0x40,4)));m.mem_write(self.ptr(sp+0x48),f[2436:2437]);m.mem_write(self.ptr(sp+0x50),f[2448:2456]);m.mem_write(self.ptr(sp+0x58),f[2440:2448])
  elif kind==9:
   self.trace(scalar('XMM1')+scalar('XMM2')+scalar('XMM3')+field(0x28,12)+field(0x30,16)+field(0x38,12)+field(0x40,12)+field(0x58,16)+field(0x60,16)+field(0x68,12)+field(0x70,12)+field(0x78,12)+bytes(m.mem_read(sp+0x80,4)));m.mem_write(self.ptr(sp+0x88),f[2456:2464])
  else:
   self.trace(scalar('XMM1')+bytes(m.mem_read(r('R8'),12))+bytes(m.mem_read(r('R9'),12))+b''.join(bytes(m.mem_read(sp+at,4)) for at in (0x28,0x30,0x38)));m.mem_write(self.ptr(sp+0x40),f[2464:2480])
  m.reg_write(x.UC_X86_REG_RAX,answer);m.reg_write(x.UC_X86_REG_RIP,self.ptr(sp));m.reg_write(x.UC_X86_REG_RSP,sp+8)
 def evidence(self):return {'native_child_calls':self.calls}
 def evaluate(self,f):
  if len(f)!=2520:raise ValueError('Radar parent wire')
  self.fixture=f;self.digest=14695981039346656037
  if not hasattr(self,'calls'):self.calls={}
  flight,state,context,view,records,provider=(self.base+n for n in (0x1000,0x3000,0x4000,0x5000,0x6000,0x8000));self.m.mem_write(flight,f[:1184]+bytes(0x710-1184));self.m.mem_write(state,bytes(0x300));self.m.mem_write(state,f[1184:1560]);self.write(state+0xc8,'<Q',flight);self.write(state+0x138,'<QQ',flight+0x80,flight+0x488);self.m.mem_write(context,bytes(0x100));self.write(context+8,'<Q',self.base+0x7000);self.write(self.base+0x7000,'<Q',provider if struct.unpack_from('<I',f,2016)[0] else 0);self.write(provider,'<Q',provider+0x100)
  for at,address in ((0x40,0x22001f340),(0x68,0x22001f368),(0x80,0x22001f380)):self.write(provider+0x100+at,'<Q',address)
  self.write(context+0x10,'<Q',view);self.write(view,'<QQ',records,struct.unpack_from('<I',f,1692)[0]);self.m.mem_write(records,f[1696:2016]);self.m.mem_write(context+0x4c,f[1560:1616]);self.m.mem_write(context+0x84,f[1616:1672]);self.m.mem_write(context+0x48,f[1672:1676]);self.m.mem_write(context+0xbc,f[1676:1677]);self.m.mem_write(context+0xc0,f[1684:1692]);self.m.mem_write(context+0x28,f[2480:2512]);self.map(0x147b2466e,f[2512:2513]);self.map(0x147b24688,f[2516:2520]);self.m.mem_write(self.sp-0x3000,bytes(0x3100));self.write(self.sp,'<Q',self.stop)
  for reg,value in ((x.UC_X86_REG_RCX,state),(x.UC_X86_REG_RDX,context),(x.UC_X86_REG_XMM2,struct.unpack_from('<I',f,1680)[0]),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(reg,value)
  self.m.emu_start(0x145524c20,self.stop,count=500000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Radar parent instruction budget')
  result=bytearray(self.m.mem_read(state,376))
  for at,expected in ((0xc8,flight),(0x138,flight+0x80),(0x140,flight+0x488)):
   if struct.unpack_from('<Q',result,at)[0]!=expected:raise ValueError('Radar parent property identity changed')
   result[at:at+8]=f[1184+at:1192+at]
  return bytes(result)+struct.pack('<QI',self.digest,0)
