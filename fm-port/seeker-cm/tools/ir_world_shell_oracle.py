"""Current source-interface pose/position/bounds/extent; original scalar math."""
import hashlib,struct
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from native_oracle import Oracle
from native_power_windows import NativePower
RANGES={0x14141d250:0x14141d663,0x14141d670:0x14141d71f,0x14141d720:0x14141d771,0x1402a5300:0x1402a5312,0x146c714f4:0x146c71720}
class IrShellOracle(Oracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary);self.hashes={};self.math=NativePower(self.pe);self.map(self.base+0x20000,bytes(0x10000));md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a,e in RANGES.items():
   code=self.pe.read(a,e-a);self.map(a,code);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest()
   for ins in md.disasm(code,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      addr=ins.address+ins.size+op.mem.disp;n=max(16,op.size);self.map(addr,self.pe.read(addr,n) if self.pe.offset(addr) is not None else bytes(n))
  for a in (0x146c6fc60,0x146c2e810):self.map(a,b'\xc3');self.m.hook_add(uc.UC_HOOK_CODE,self.service,begin=a,end=a)
 def guard(self,m,a,size,_):
  if a in (0x146c6fc60,0x146c2e810) or any(lo<=a<hi for lo,hi in RANGES.items()):return
  return super().guard(m,a,size,_)
 def service(self,m,a,size,_):
  if a==0x146c6fc60:
   value=struct.unpack('<f',struct.pack('<I',m.reg_read(x.UC_X86_REG_XMM0)&0xffffffff))[0];value=self.math.scalar('sin',value,self.dispatch);m.reg_write(x.UC_X86_REG_XMM0,struct.unpack('<I',struct.pack('<f',value))[0]);self.sin_calls+=1
  elif m.reg_read(x.UC_X86_REG_RCX)!=0x20:raise ValueError('Unexpected acos status service')
  else:self.status_calls+=1
  sp=m.reg_read(x.UC_X86_REG_RSP);m.reg_write(x.UC_X86_REG_RIP,struct.unpack('<Q',m.mem_read(sp,8))[0]);m.reg_write(x.UC_X86_REG_RSP,sp+8)
 def evaluate_shell(self,f):
  self.dispatch=struct.unpack_from('<I',f,116)[0];self.sin_calls=self.status_calls=0
  iface=self.base+0x20000;body=self.base+0x21000;out=self.base+0x23000;self.m.mem_write(body,bytes(0x808));self.write(iface+0x28,'<Q',body);self.m.mem_write(body+0x1c8,f[:56]);self.m.mem_write(body+0x244,f[56:112]);self.m.mem_write(body+0x150,f[120:124]);self.m.mem_write(body+0x180,f[124:128]);self.m.mem_write(out,bytes(104))
  for entry,destination in ((0x14141d250,out),(0x14141d670,out+40),(0x1402a5300,out+52),(0x14141d720,out+76)):
   self.m.mem_write(self.sp,bytes(0x100));self.write(self.sp,'<Q',self.stop);self.write(self.sp+0x28,'<Q',out+24)
   for reg,value in ((x.UC_X86_REG_RCX,iface),(x.UC_X86_REG_RDX,destination),(x.UC_X86_REG_R8,out),(x.UC_X86_REG_R9,out+12),(x.UC_X86_REG_XMM1,struct.unpack_from('<I',f,112)[0]),(x.UC_X86_REG_XMM2,struct.unpack_from('<I',f,112)[0]),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(reg,value)
   self.m.emu_start(entry,self.stop,count=20000)
   if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Shell-interface instruction budget')
  return bytes(self.m.mem_read(out,100))+struct.pack('<I',1)
