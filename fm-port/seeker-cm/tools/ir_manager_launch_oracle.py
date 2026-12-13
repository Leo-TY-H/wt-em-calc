"""Original parent launch reset with real optical point jitter and shared RNG."""
import hashlib,struct
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from random_oracle import RandomOracle
START,END=0x14402d9f0,0x14402dc28
class IrLaunchOracle(RandomOracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary);code=self.pe.read(START,END-START);self.map(START,code);self.hashes[hex(START)]=hashlib.sha256(code).hexdigest();md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for ins in md.disasm(code,START):
   for op in ins.operands:
    if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
     p=ins.address+ins.size+op.mem.disp;n=max(16,op.size);self.map(p,self.pe.read(p,n) if self.pe.offset(p) is not None else bytes(n))
  self.map(0x14067e2f0,b'\xc3');self.m.hook_add(uc.UC_HOOK_CODE,self.channel,begin=0x14067e2f0,end=0x14067e2f0)
 def guard(self,m,a,size,_):
  if START<=a<END or a==0x14067e2f0:return
  return super().guard(m,a,size,_)
 def trace_bytes(self,data):
  for value in data:self.digest=((self.digest^value)*1099511628211)&0xffffffffffffffff
 def ray(self,m,a,size,_):
  sp=m.reg_read(x.UC_X86_REG_RSP);pointer=lambda o:struct.unpack('<Q',m.mem_read(sp+o,8))[0]
  self.trace_bytes(struct.pack('<I',1)+bytes(m.mem_read(m.reg_read(x.UC_X86_REG_RCX),12))+bytes(m.mem_read(m.reg_read(x.UC_X86_REG_RDX),12))+struct.pack('<I',m.reg_read(x.UC_X86_REG_XMM2)&0xffffffff)+bytes(m.mem_read(sp+0x30,4))+bytes(m.mem_read(pointer(0x38),4)))
  m.mem_write(pointer(0x38),self.fixture[1476:1480]);self.write(pointer(0x40),'<I',17);m.reg_write(x.UC_X86_REG_RAX,struct.unpack_from('<I',self.fixture,1472)[0]);self.return_from_service()
 def channel(self,m,a,size,_):
  self.trace_bytes(struct.pack('<IBB',2,m.reg_read(x.UC_X86_REG_RDX)&255,m.reg_read(x.UC_X86_REG_R8)&255));self.return_from_service()
 def evaluate_launch(self,f):
  if len(f)!=1484:raise ValueError('Launch wire size')
  self.fixture=f;self.digest=14695981039346656037;flight,optical,guidance,state,context,body,seed=(self.base+n for n in (0x1000,0x2000,0x3000,0x8000,0x9000,0xa000,0xb000))
  self.m.mem_write(state,f[:560]);self.m.mem_write(flight,f[560:1092]);self.m.mem_write(optical,f[1092:1276]);self.m.mem_write(guidance,f[1276:1412]);self.m.mem_write(body,f[1412:1468]);self.m.mem_write(seed,f[1468:1472]);self.write(state+0xc8,'<Q',flight);self.write(state+0xe0,'<Q',optical);self.write(state+0x228,'<Q',guidance);self.write(context+0x10,'<Q',self.base+0xc000);self.map(0x14805f068,f[1480:1484])
  self.m.mem_write(self.sp,bytes(0x100));self.write(self.sp,'<Q',self.stop)
  for reg,v in ((x.UC_X86_REG_RCX,state),(x.UC_X86_REG_RDX,context),(x.UC_X86_REG_R8,body),(x.UC_X86_REG_R9,seed),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(reg,v)
  self.m.emu_start(START,self.stop,count=200000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Launch original instruction budget')
  result=bytearray(self.m.mem_read(state,560))
  for o in (0xc8,0xe0,0x228):result[o:o+8]=f[o:o+8]
  return bytes(result)+bytes(self.m.mem_read(seed,4))+struct.pack('<QI',self.digest,0)
