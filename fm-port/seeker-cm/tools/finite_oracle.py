import struct,hashlib
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from native_oracle import Oracle

FUNCTIONS={0x1434eea60:0x1434ef7e6,0x146c2f9a0:0x146c2fc47,0x146c70c90:0x146c70e7a,0x146c495f0:0x146c49697}
class FiniteOracle(Oracle):
 def __init__(self,repo,binary):
  self.services={0x146c2d5d4,0x146c2e810};super().__init__(repo,binary)
  md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True;self.hashes={}
  for a,e in FUNCTIONS.items():
   if self.pe.function(a)!=(a,e):raise ValueError('Function boundary differs from audit')
   code=self.pe.read(a,e-a);self.map(a,code);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest()
   for ins in md.disasm(code,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      addr=ins.address+ins.size+op.mem.disp;n=max(op.size,16);self.map(addr,self.pe.read(addr,n) if self.pe.offset(addr) is not None else bytes(n))
  for a in self.services:self.map(a,b'\xc3')
  self.map(0x147b672f8,bytes(4));self.native_math=None;self.fused=False;self.reports=0;self.flags=0
  self.m.hook_add(uc.UC_HOOK_CODE,self.service)
 def guard(self,m,address,size,_):
  if address in self.services or any(a<=address<e for a,e in FUNCTIONS.items()):return
  return super().guard(m,address,size,_)
 def service(self,m,address,size,_):
  if address==0x146c2f9a0 and self.fused:
   value=struct.unpack('<f',struct.pack('<I',m.reg_read(x.UC_X86_REG_XMM0)&0xffffffff))[0]
   if -9600.<=float(value)*92.33248261689366<8192.:
    from native_power_windows import NativePower
    if self.native_math is None:self.native_math=NativePower(self.pe)
    result=self.native_math.exp(value)
    m.reg_write(x.UC_X86_REG_XMM0,struct.unpack('<I',struct.pack('<f',result))[0]);self.return_from_service();return
  if address in self.services:
   if address==0x146c2d5d4:
    # Diagnostic error service only; the original wrapper retains its computed return.
    name=bytes(m.mem_read(m.reg_read(x.UC_X86_REG_RCX),8)).split(b'\0')[0]
    if name!=b'expf':raise ValueError('Unexpected domain error '+repr(name))
    self.reports+=1
   else:self.flags+=1 # floating exception status service; numerical mode remains explicit
   self.return_from_service()
 def return_from_service(self):
  sp=self.m.reg_read(x.UC_X86_REG_RSP);ret=struct.unpack('<Q',self.m.mem_read(sp,8))[0]
  self.m.reg_write(x.UC_X86_REG_RSP,sp+8);self.m.reg_write(x.UC_X86_REG_RIP,ret)
 def evaluate_finite(self,fixture):
  self.fused=bool(struct.unpack_from('<I',fixture,256)[0]);packet=self.base+0xd000;result=self.base+0xe000
  self.m.mem_write(packet,fixture[:192]);self.m.mem_write(result-16,b'\xa5'*96);self.m.mem_write(result,fixture[192:256])
  self.m.mem_write(self.sp,bytes(0x100));self.write(self.sp,'<Q',self.stop)
  for reg,value in ((x.UC_X86_REG_RCX,packet),(x.UC_X86_REG_RDX,result),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(reg,value)
  self.m.emu_start(0x1434eea60,self.stop,count=100000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Original instruction budget')
  if bytes(self.m.mem_read(result-16,16))!=b'\xa5'*16 or bytes(self.m.mem_read(result+64,16))!=b'\xa5'*16:raise ValueError('Original canary overwrite')
  if bytes(self.m.mem_read(packet,192))!=fixture[:192]:raise ValueError('Original packet modified')
  return struct.pack('<I',self.m.reg_read(x.UC_X86_REG_RAX)&255)+bytes(self.m.mem_read(result,64))
