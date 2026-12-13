import hashlib,struct
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from native_oracle import Oracle
from native_power_windows import NativePower
RANGES={0x1437d95c0:0x1437d9a08,0x146c70c90:0x146c70e7a}
class DispersionOracle(Oracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary);self.math=NativePower(self.pe);self.hashes={};self.calls=0;self.flags=0
  md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a,e in RANGES.items():
   code=self.pe.read(a,e-a);self.map(a,code);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest()
   for ins in md.disasm(code,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      addr=ins.address+ins.size+op.mem.disp;n=max(16,op.size);self.map(addr,self.pe.read(addr,n) if self.pe.offset(addr) is not None else bytes(n))
  self.table=self.pe.read(0x147b24800,2048);self.map(0x147b24800,self.table)
  self.map(0x146c6fc60,b'\xc3');self.m.hook_add(uc.UC_HOOK_CODE,self.sine,begin=0x146c6fc60,end=0x146c6fc60)
  self.map(0x146c2e810,b'\xc3');self.m.hook_add(uc.UC_HOOK_CODE,self.fp_status,begin=0x146c2e810,end=0x146c2e810)
 def guard(self,m,address,size,_):
  if address in (0x146c6fc60,0x146c2e810) or any(a<=address<e for a,e in RANGES.items()):return
  return super().guard(m,address,size,_)
 def fp_status(self,m,address,size,_):
  if m.reg_read(x.UC_X86_REG_RCX)!=0x20:raise ValueError('Unexpected asin status service')
  self.flags+=1;sp=m.reg_read(x.UC_X86_REG_RSP)
  m.reg_write(x.UC_X86_REG_RIP,struct.unpack('<Q',m.mem_read(sp,8))[0]);m.reg_write(x.UC_X86_REG_RSP,sp+8)
 def sine(self,m,address,size,_):
  v=struct.unpack('<f',struct.pack('<I',m.reg_read(x.UC_X86_REG_XMM0)&0xffffffff))[0]
  answer=self.math.scalar('sin',v,self.dispatch);self.calls+=1
  m.reg_write(x.UC_X86_REG_XMM0,struct.unpack('<I',struct.pack('<f',answer))[0]);sp=m.reg_read(x.UC_X86_REG_RSP)
  m.reg_write(x.UC_X86_REG_RIP,struct.unpack('<Q',m.mem_read(sp,8))[0]);m.reg_write(x.UC_X86_REG_RSP,sp+8)
 def evaluate_dispersion(self,f):
  kind,self.dispatch,seed=struct.unpack_from('<3I',f);result=bytearray(b'\xa5'*20)
  if kind==0:
   value=self.math.scalar('sin',struct.unpack_from('<f',f,12)[0],self.dispatch);struct.pack_into('<2If',result,0,1,seed,value);return bytes(result)
  params,angles,override,frame,state=(self.base+n for n in (0x8000,0x8100,0x8200,0x8300,0x8400));out=self.base+0x9000
  self.m.mem_write(params,f[16:36]);self.m.mem_write(angles,f[36:44]);self.m.mem_write(override,f[44:52]);self.m.mem_write(frame,f[52:100]);self.write(state,'<I',seed);self.m.mem_write(out,b'\xa5'*12)
  self.m.mem_write(self.sp,bytes(0x100));self.write(self.sp,'<Q',self.stop);self.write(self.sp+0x28,'<Q',frame);self.write(self.sp+0x30,'<Q',state);self.m.mem_write(self.sp+0x38,f[100:104])
  for reg,v in ((x.UC_X86_REG_RCX,out),(x.UC_X86_REG_RDX,params),(x.UC_X86_REG_R8,angles),(x.UC_X86_REG_R9,override),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(reg,v)
  self.m.emu_start(0x1437d95c0,self.stop,count=20000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Dispersion instruction budget')
  struct.pack_into('<I',result,0,1);result[4:8]=self.m.mem_read(state,4);result[8:20]=self.m.mem_read(out,12);return bytes(result)
