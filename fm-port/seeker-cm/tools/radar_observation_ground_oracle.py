import hashlib,struct
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from filter_oracle import FilterOracle
from native_power_windows import NativePower
START=0x144144420
class RadarGroundOracle(FilterOracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary);self.end=self.pe.function(START)[1];code=self.pe.read(START,self.end-START);self.map(START,code);self.hashes[hex(START)]=hashlib.sha256(code).hexdigest();md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for ins in md.disasm(code,START):
   for op in ins.operands:
    if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
     at=ins.address+ins.size+op.mem.disp;n=max(16,op.size);self.map(at,self.pe.read(at,n) if self.pe.offset(at) is not None else bytes(n))
  self.map(0x146c6fc60,b'\xc3');self.m.hook_add(uc.UC_HOOK_CODE,self.sin,begin=0x146c6fc60,end=0x146c6fc60)
 def guard(self,m,address,size,_):
  if START<=address<getattr(self,'end',START) or address==0x146c6fc60:return
  return super().guard(m,address,size,_)
 def sin(self,m,address,size,_):
  if self.native_math is None:self.native_math=NativePower(self.pe)
  value=struct.unpack('<f',struct.pack('<I',m.reg_read(x.UC_X86_REG_XMM0)&0xffffffff))[0];result=self.native_math.scalar('sin',value,int(self.fused));self.hashes['sinf']=self.native_math.scalar_hashes['sin']
  m.reg_write(x.UC_X86_REG_XMM0,struct.unpack('<I',struct.pack('<f',result))[0]);self.return_from_service()
 def evaluate(self,f):
  if len(f)!=668:raise ValueError('Ground setup wire')
  props,query,result=(self.base+n for n in (0x1000,0x8000,0x9000));self.m.mem_write(props,f[:336]);self.m.mem_write(query,f[336:592]+bytes(64));self.write(query+0x100,'<Q',props);self.m.mem_write(result-16,b'\xa5'*96);self.m.mem_write(result,f[600:664]);self.fused=bool(struct.unpack_from('<I',f,664)[0]);self.m.mem_write(self.sp,bytes(0x100));self.write(self.sp,'<Q',self.stop)
  for reg,v in ((x.UC_X86_REG_RCX,query),(x.UC_X86_REG_RDX,result),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(reg,v)
  self.m.emu_start(START,self.stop,count=100000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Ground setup instruction budget')
  if bytes(self.m.mem_read(result-16,16))!=b'\xa5'*16 or bytes(self.m.mem_read(result+64,16))!=b'\xa5'*16:raise ValueError('Ground setup canary')
  return bytes(self.m.mem_read(result,64))+struct.pack('<I',0 if f[0x3c]==1 else 1)
