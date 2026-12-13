"""Original launch tables/envelope/flags/angular admission and scalar evidence."""
import hashlib,struct
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from filter_oracle import FilterOracle
from native_power_windows import NativePower
from ir_manager_properties_oracle import native_controller_scalar
RANGES={0x145509e60:0x14550a592,0x14402ac00:0x14402ad64,0x14402ad70:0x14402adb7,0x143666e90:0x1436670cd}
class IrAdmissionOracle(FilterOracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary);self.math=NativePower(self.pe);md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a,e in RANGES.items():
   code=self.pe.read(a,e-a);self.map(a,code);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest()
   for ins in md.disasm(code,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      p=ins.address+ins.size+op.mem.disp;n=max(op.size,16);self.map(p,self.pe.read(p,n) if self.pe.offset(p) is not None else bytes(n))
  self.map(0x146c70e80,b'\xc3');self.m.hook_add(uc.UC_HOOK_CODE,self.scalar,begin=0x146c70e80,end=0x146c70e80)
 def guard(self,m,a,size,_):
  if a==0x146c70e80 or any(lo<=a<hi for lo,hi in RANGES.items()):return
  return super().guard(m,a,size,_)
 def scalar(self,m,a,size,_):
  value=struct.unpack('<f',struct.pack('<I',m.reg_read(x.UC_X86_REG_XMM0)&0xffffffff))[0]
  result=native_controller_scalar(self.math,value,self.dispatch);m.reg_write(x.UC_X86_REG_XMM0,struct.unpack('<I',struct.pack('<f',result))[0]);sp=m.reg_read(x.UC_X86_REG_RSP);m.reg_write(x.UC_X86_REG_RIP,struct.unpack('<Q',m.mem_read(sp,8))[0]);m.reg_write(x.UC_X86_REG_RSP,sp+8)
 def prepare(self):
  self.m.mem_write(self.sp,bytes(0x100));self.write(self.sp,'<Q',self.stop);self.m.reg_write(x.UC_X86_REG_RSP,self.sp);self.m.reg_write(x.UC_X86_REG_MXCSR,0x1f80)
 def run(self,entry):
  self.m.emu_start(entry,self.stop,count=100000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Admission instruction budget')
  return self.m.reg_read(x.UC_X86_REG_RAX)&255
 def evaluate(self,f):
  word=lambda o:struct.unpack_from('<I',f,o)[0];flight,body,aim,points,coeff,out=(self.base+n for n in (0x1000,0x2000,0x3000,0x4000,0x5000,0x6000));self.dispatch=word(952)
  self.m.mem_write(flight,f[:288]);self.m.mem_write(body,f[288:344]);self.m.mem_write(aim,f[344:436]);self.m.mem_write(points,f[436:484]);self.m.mem_write(coeff,f[484:916]);self.write(flight+0x58,'<QIIQQII',points,word(916),word(916),coeff,0,word(920),word(920))
  self.map(0x147b23d00,f[924:928]);self.map(0x147b23cf8,f[928:932]);self.map(0x147b29470,f[932:936]);self.map(0x147b672f8,bytes(4));self.m.mem_write(out,b'\xa5'*64)
  self.prepare()
  for j,r in enumerate((x.UC_X86_REG_XMM0,x.UC_X86_REG_XMM1,x.UC_X86_REG_XMM2,x.UC_X86_REG_XMM3)):self.m.reg_write(r,word(960+j*4))
  for off,v in ((0x28,flight+0x58),(0x30,out+8),(0x38,out+16),(0x40,out+20),(0x48,out+28)):self.write(self.sp+off,'<Q',v)
  table=self.run(0x145509e60);self.prepare()
  for r,v in ((x.UC_X86_REG_RCX,flight),(x.UC_X86_REG_RDX,body),(x.UC_X86_REG_R8,aim),(x.UC_X86_REG_R9,out+32)):self.m.reg_write(r,v)
  for off,v in ((0x28,out+40),(0x30,out+48),(0x38,out+52),(0x40,out+60)):self.write(self.sp+off,'<Q',v)
  envelope=self.run(0x14402ac00);self.prepare()
  for r,v in ((x.UC_X86_REG_RCX,aim),(x.UC_X86_REG_RDX,body+12),(x.UC_X86_REG_XMM2,word(980)),(x.UC_X86_REG_XMM3,word(984))):self.m.reg_write(r,v)
  angular=self.run(0x143666e90);self.prepare();self.m.reg_write(x.UC_X86_REG_RCX,flight);self.run(0x14402ad70);flags=self.m.reg_read(x.UC_X86_REG_RAX)&0xffffffff
  tangent=native_controller_scalar(self.math,struct.unpack_from('<f',f,976)[0],self.dispatch)
  return bytes(self.m.mem_read(out,64))+struct.pack('<4IfI',table,envelope,angular,flags,tangent,0)
