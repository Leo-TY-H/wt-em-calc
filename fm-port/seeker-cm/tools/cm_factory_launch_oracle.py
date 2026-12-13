"""Original current motor launch quaternion variation and original scalar math."""
import hashlib,struct
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from native_oracle import Oracle
from native_power_windows import NativePower
RANGE=(0x143c40890,0x143c40bd8)
VELOCITY_RANGE=(0x143c40380,0x143c4088b)
class CmFactoryLaunchOracle(Oracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary);self.math=NativePower(self.pe);self.hashes={};md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True;a,e=RANGE;code=self.pe.read(a,e-a);self.map(a,code);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest()
  for ins in md.disasm(code,a):
   for op in ins.operands:
    if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
     p=ins.address+ins.size+op.mem.disp;n=max(16,op.size);self.map(p,self.pe.read(p,n) if self.pe.offset(p) is not None else bytes(n))
  a,e=VELOCITY_RANGE;code=self.pe.read(a,e-a);self.map(a,code);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest()
  for ins in md.disasm(code,a):
   for op in ins.operands:
    if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
     p=ins.address+ins.size+op.mem.disp;n=max(16,op.size);self.map(p,self.pe.read(p,n) if self.pe.offset(p) is not None else bytes(n))
  self.table=self.pe.read(0x147b25000,2048)
  if hashlib.sha256(self.table).hexdigest()!='b50a7d8183c1166f5fcf8e815dc317280fb96dad0fb519664d0f5317c8f9b580':raise ValueError('Current launch variation table')
  self.map(0x147b25000,self.table);self.map(self.base+0x20000,bytes(0x3000))
  for a in (0x146c6fc60,0x146c70360):self.map(a,b'\xc3');self.m.hook_add(uc.UC_HOOK_CODE,self.service,begin=a,end=a)
 def guard(self,m,a,size,_):
  if a in (0x146c6fc60,0x146c70360) or any(lo<=a<hi for lo,hi in (RANGE,VELOCITY_RANGE)):return
  return super().guard(m,a,size,_)
 def service(self,m,a,size,_):
  kind=1 if a==0x146c6fc60 else 2;self.code=(self.code<<4)|kind;self.calls+=1
  value=struct.unpack('<f',struct.pack('<I',m.reg_read(x.UC_X86_REG_XMM0)&0xffffffff))[0];value=self.math.scalar('sin' if kind==1 else 'cos',value,self.dispatch);m.reg_write(x.UC_X86_REG_XMM0,struct.unpack('<I',struct.pack('<f',value))[0])
  sp=m.reg_read(x.UC_X86_REG_RSP);m.reg_write(x.UC_X86_REG_RIP,struct.unpack('<Q',m.mem_read(sp,8))[0]);m.reg_write(x.UC_X86_REG_RSP,sp+8)
 def evaluate(self,f):
  if len(f)!=64:raise ValueError('Launch variation wire')
  word=lambda n:struct.unpack_from('<I',f,n)[0];self.dispatch=word(16);self.code=self.calls=0;props=self.base+0x20000;quaternion=self.base+0x21000
  self.m.mem_write(props+0x1e4,f[:4]);self.m.mem_write(quaternion,f[20:36]);self.map(0x147b202b8,f[12:16]);self.m.mem_write(self.sp,bytes(256));self.write(self.sp,'<Q',self.stop)
  velocity=quaternion+32;is_velocity=bool(word(56)&0x80000000)
  if is_velocity:
   self.write(props,'<I',(word(56)>>8)&7);self.m.mem_write(props+8,f[48:52]);self.write(props+0x1d8,'<B',word(56)&1);self.m.mem_write(props+0x1dc,f[52:56]);self.map(0x147b27c00,f[60:64]);self.m.mem_write(velocity,f[36:48]);self.write(self.sp+0x28,'<Q',velocity)
   registers=((x.UC_X86_REG_RCX,props),(x.UC_X86_REG_RDX,quaternion),(x.UC_X86_REG_XMM2,word(4)),(x.UC_X86_REG_R9,word(8)))
  else:registers=((x.UC_X86_REG_RCX,props),(x.UC_X86_REG_XMM1,word(4)),(x.UC_X86_REG_R8,word(8)),(x.UC_X86_REG_R9,quaternion))
  for r,v in (*registers,(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(r,v)
  self.m.emu_start(VELOCITY_RANGE[0] if is_velocity else RANGE[0],self.stop,count=20000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Launch variation instruction budget')
  result=bytes(self.m.mem_read(velocity,12))+bytes(4) if is_velocity else bytes(self.m.mem_read(quaternion,16))
  return bytes(4)+bytes(self.m.mem_read(0x147b202b8,4))+result+struct.pack('<II',self.code,self.calls)
