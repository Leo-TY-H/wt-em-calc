import hashlib,struct
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from designation_oracle import DesignationOracle
START,END=0x144151960,0x144151de4
class RandomOracle(DesignationOracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary);code=self.pe.read(START,END-START);self.map(START,code);self.hashes[hex(START)]=hashlib.sha256(code).hexdigest();md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for ins in md.disasm(code,START):
   for op in ins.operands:
    if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
     a=ins.address+ins.size+op.mem.disp;n=max(op.size,16);self.map(a,self.pe.read(a,n) if self.pe.offset(a) is not None else bytes(n))
  self.map(0x1413d97b0,b'\xc3');self.m.hook_add(uc.UC_HOOK_CODE,self.ray,begin=0x1413d97b0,end=0x1413d97b0)
 def guard(self,m,address,size,_):
  if START<=address<END or address==0x1413d97b0:return
  return super().guard(m,address,size,_)
 def ray(self,m,address,size,_):
  sp=m.reg_read(x.UC_X86_REG_RSP);self.rays+=1
  self.trace=bytes(m.mem_read(m.reg_read(x.UC_X86_REG_RCX),12))+bytes(m.mem_read(m.reg_read(x.UC_X86_REG_RDX),12))+struct.pack('<I',m.reg_read(x.UC_X86_REG_XMM2)&0xffffffff)+bytes(m.mem_read(sp+0x30,4))
  if (m.reg_read(x.UC_X86_REG_XMM3)&0xffffffff) or struct.unpack('<Q',m.mem_read(sp+0x28,8))[0]:raise ValueError('Ray fixed arguments differ')
  distance=struct.unpack('<Q',m.mem_read(sp+0x38,8))[0];identity=struct.unpack('<Q',m.mem_read(sp+0x40,8))[0];m.mem_write(distance,self.fixture[340:344]);self.write(identity,'<I',17);m.reg_write(x.UC_X86_REG_RAX,struct.unpack_from('<I',self.fixture,336)[0]);self.return_from_service()
 def evaluate_random(self,f):
  self.fixture=f;self.rays=0;self.trace=b'\xa5'*32;props,state,body,seed=(self.base+n for n in (0x1000,0x8000,0x9000,0xa000))
  self.m.mem_write(props,f[:184]);self.m.mem_write(state,f[184:288]);self.write(state,'<Q',props);self.m.mem_write(body,f[288:332]);self.m.mem_write(seed,f[332:336]);self.map(0x14805f068,f[344:348]);self.m.mem_write(self.sp,bytes(0x100));self.write(self.sp,'<Q',self.stop)
  for reg,v in ((x.UC_X86_REG_RCX,state),(x.UC_X86_REG_RDX,body),(x.UC_X86_REG_R8,seed),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(reg,v)
  self.m.emu_start(START,self.stop,count=100000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Original instruction budget')
  raw=bytearray(self.m.mem_read(state,104))
  if struct.unpack_from('<Q',raw)[0]!=props:raise ValueError('Property reference changed')
  raw[:8]=f[184:192];return bytes(raw)+bytes(self.m.mem_read(seed,4))+struct.pack('<I',self.rays)+self.trace
