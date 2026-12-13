import hashlib,struct
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from designation_oracle import DesignationOracle
RANGES={0x144151df0:0x144153f02,0x144151870:0x14415195b,0x1434f1ae0:0x1434f1c58,0x14414c270:0x14414c465}
class ModesOracle(DesignationOracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary);md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a,e in RANGES.items():
   # The exact unwind end can include padding after the early ordinary return.
   code=self.pe.read(a,e-a);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest();self.map(a,code)
   for ins in md.disasm(code,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      addr=ins.address+ins.size+op.mem.disp;n=max(op.size,16);self.map(addr,self.pe.read(addr,n) if self.pe.offset(addr) is not None else bytes(n))
  self.map(0x14734f5b0,self.pe.read(0x14734f5b0,16));self.map(0x14414c470,b'\xc3');self.m.hook_add(uc.UC_HOOK_CODE,self.observation,begin=0x14414c470,end=0x14414c470)
 def guard(self,m,address,size,_):
  if address==0x14414c470 or any(a<=address<e for a,e in RANGES.items()):return
  return super().guard(m,address,size,_)
 def pointer(self,address):return struct.unpack('<Q',self.m.mem_read(address,8))[0]
 def observation(self,m,address,size,_):
  f=self.fixture;sp=m.reg_read(x.UC_X86_REG_RSP);state=m.reg_read(x.UC_X86_REG_RCX);self.calls+=1
  collect,query,surface=[m.mem_read(sp+o,1)[0] for o in (0x28,0x30,0x38)];part=self.pointer(sp+0x40)
  raw=bytearray(m.mem_read(state,104));raw[:8]=f[184:192];self.trace=bytes(raw)+struct.pack('<I',m.reg_read(x.UC_X86_REG_XMM3)&0xffffffff)+bytes((collect,query,surface,m.mem_read(part,1)[0]))
  for offset,data in ((0x48,f[448:460]),(0x50,f[460:464]),(0x58,f[464:465]),(0x68,f[472:484])):m.mem_write(self.pointer(sp+offset),data)
  for offset,data in ((56,f[468:472]),(84,f[484:488]),(92,f[488:492]),(96,f[492:496]),(88,f[496:500])):m.mem_write(state+offset,data)
  m.mem_write(part,f[500:501]);count=struct.unpack_from('<I',f,504)[0] if collect else 0;reports=self.pointer(sp+0x60);self.write(reports,'<I',count)
  if count:m.mem_write(reports+4,f[508:508+count*8])
  accepted=struct.unpack_from('<I',f,444)[0]
  if accepted:m.mem_write(state+60,bytes(1))
  m.reg_write(x.UC_X86_REG_RAX,accepted);m.reg_write(x.UC_X86_REG_RIP,self.pointer(sp));m.reg_write(x.UC_X86_REG_RSP,sp+8)
 def evaluate_modes(self,f):
  self.fixture=f;self.calls=0;self.trace=b'\xa5'*112
  props,state,old,body,designation,out,reports,part=(self.base+n for n in (0x1000,0x8000,0x9000,0x9100,0xa000,0xb000,0xb100,0xb200))
  self.m.mem_write(props,f[:184]);self.m.mem_write(state,f[184:288]);self.write(state,'<Q',props);self.m.mem_write(old,f[288:332]);self.m.mem_write(body,f[332:376]);self.m.mem_write(designation,f[376:404]);self.m.mem_write(out,b'\xa5'*48);self.m.mem_write(out,f[432:440]);self.m.mem_write(reports,b'\xa5'*68);self.m.mem_write(part,f[440:441])
  self.map(0x147b2466d,f[420:421]);self.map(0x147b24694,f[424:425]);self.map(0x147b24680,f[428:432])
  self.m.mem_write(self.sp,bytes(0x100));self.write(self.sp,'<Q',self.stop)
  for offset,ptr in ((0x28,old),(0x30,body),(0x50,part),(0x58,out+20),(0x60,out),(0x68,out+8),(0x70,out+24),(0x78,out+28),(0x80,reports),(0x88,out+32)):self.write(self.sp+offset,'<Q',ptr)
  self.m.mem_write(self.sp+0x38,f[412:413]);self.m.mem_write(self.sp+0x40,f[416:417]);self.m.mem_write(self.sp+0x90,f[408:412]);self.write(self.sp+0x48,'<f',0.)
  for reg,v in ((x.UC_X86_REG_RCX,state),(x.UC_X86_REG_RDX,self.base+0xc000),(x.UC_X86_REG_R8,struct.unpack_from('<I',f,404)[0]),(x.UC_X86_REG_R9,designation),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(reg,v)
  self.m.emu_start(0x144151df0,self.stop,count=200000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Original instruction budget')
  raw=bytearray(self.m.mem_read(state,104))
  if struct.unpack_from('<Q',raw)[0]!=props:raise ValueError('Property reference changed')
  raw[:8]=f[184:192]
  return bytes(raw)+bytes(self.m.mem_read(out,20))+struct.pack('<I',self.m.mem_read(out+20,1)[0])+bytes(self.m.mem_read(out+24,4))+struct.pack('<I',self.m.mem_read(out+28,1)[0])+bytes(self.m.mem_read(reports,4))+bytes(self.m.mem_read(out+32,12))+bytes(self.m.mem_read(reports+4,64))+struct.pack('<iI',struct.unpack('<b',self.m.mem_read(part,1))[0],self.calls)+self.trace
