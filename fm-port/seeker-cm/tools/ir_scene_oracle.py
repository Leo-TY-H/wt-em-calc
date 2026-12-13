"""Original observer -> band -> candidate, preserving source service order."""
import hashlib,struct
import capstone as cs
from unicorn import x86_const as x
from observation_oracle import ObservationOracle
from finite_oracle import FUNCTIONS as FINITE_FUNCTIONS
RANGES={0x144150e80:0x14415186e,0x14414ba40:0x14414c26c}
class IrSceneOracle(ObservationOracle):
 def __init__(self,repo,binary):
  self.scene_addresses={0x22001f510:5,0x22001f538:2,0x22001f550:3,0x22001f560:4,0x22001f558:6,0x1413d97b0:8,0x1405f4770:9}
  super().__init__(repo,binary);self.services.discard(0x144150e80);md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a,e in {**FINITE_FUNCTIONS,**RANGES}.items():
   code=self.pe.read(a,e-a);self.map(a,code);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest()
   for ins in md.disasm(code,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      p=ins.address+ins.size+op.mem.disp;n=max(16,op.size);self.map(p,self.pe.read(p,n) if self.pe.offset(p) is not None else bytes(n))
  for a in self.scene_addresses:self.map(a,b'\xc3')
  self.finite_services={0x146c2d5d4,0x146c2e810};self.native_math=None;self.reports=self.flags=0
  for a in self.finite_services:self.map(a,b'\xc3')
  self.map(0x1476b8d30,self.pe.read(0x1476b8d30,241*8))
  for offset,address in ((0x10,0x22001f510),(0x38,0x22001f538),(0x50,0x22001f550),(0x60,0x22001f560),(0x58,0x22001f558)):
   self.write(self.base+0x11000+offset,'<Q',address)
 def guard(self,m,a,size,_):
  if a in self.scene_addresses or a in self.finite_services or any(lo<=a<hi for lo,hi in {**FINITE_FUNCTIONS,**RANGES}.items()):return
  return super().guard(m,a,size,_)
 def trace(self,data):
  for value in data:self.digest=((self.digest^value)*1099511628211)&0xffffffffffffffff
 def service(self,m,a,size,_):
  if a in getattr(self,'finite_services',()):
   if a==0x146c2d5d4:
    name=bytes(m.mem_read(m.reg_read(x.UC_X86_REG_RCX),8)).split(b'\0')[0]
    if name!=b'expf':raise ValueError('Unexpected finite domain service')
    self.reports+=1
   else:self.flags+=1
   sp=m.reg_read(x.UC_X86_REG_RSP);m.reg_write(x.UC_X86_REG_RIP,self.ptr(sp));m.reg_write(x.UC_X86_REG_RSP,sp+8);return
  if a not in self.scene_addresses and a not in self.services:return
  sp=m.reg_read(x.UC_X86_REG_RSP);r=lambda n:m.reg_read(getattr(x,'UC_X86_REG_'+n));answer=0;f=self.fixture
  if a==0x1405fb4f0:
   self.trace(struct.pack('<I',1)+bytes(m.mem_read(r('RDX'),12))+bytes(m.mem_read(r('R8'),12))+struct.pack('<I',r('XMM3')&0xffffffff))
   packet=bytearray(m.mem_read(self.ptr(sp+0x50),16));packet[7]=packet[14]=packet[15]=0
   self.trace(b''.join(bytes(m.mem_read(sp+o,4)) for o in (0x28,0x30,0x38,0x40,0x48))+bytes(packet))
   n=struct.unpack_from('<I',f,344)[0];out=self.ptr(sp+0x58)
   for i in range(n):self.write(self.base+0x13000+i*8,'<Q',self.base+0x8000+i*0x100)
   self.write(out,'<QII',self.base+0x13000,n,n);answer=bool(n)
  elif a==0x22001f318:
   index=(r('RCX')-self.base-0x8000)//0x100;self.trace(struct.pack('<2I',7,index));answer=struct.unpack_from('<I',f,496+index*152)[0]
  elif a in self.scene_addresses:
   kind=self.scene_addresses[a]
   if kind<8:
    index=(r('RCX')-self.base-0x8000)//0x100;row=f[348+index*152:500+index*152];self.trace(struct.pack('<2I',kind,index))
    if kind==2:
     self.trace(struct.pack('<I',r('XMM1')&0xffffffff));m.mem_write(r('R8'),row[:12]);m.mem_write(r('R9'),row[12:24]);m.mem_write(self.ptr(sp+0x28),row[24:40])
    elif kind==3:self.trace(struct.pack('<I',r('R8')&0xffffffff));m.mem_write(r('RDX'),row[40:64])
    elif kind==4:m.mem_write(r('RDX'),row[64:88])
    elif kind==5:
     request=struct.pack('<I',r('R9')&0xffffffff)+bytes(m.mem_read(sp+0x28,4))+bytes(m.mem_read(sp+0x30,4))
     request+=bytes(m.mem_read(self.ptr(sp+0x38),48))+bytes(m.mem_read(self.ptr(sp+0x40),16))+bytes(m.mem_read(self.ptr(sp+0x48),12))
     request+=b''.join(bytes(m.mem_read(sp+o,4)) for o in (0x50,0x58,0x60,0x68));self.trace(request)
     result=bytearray(row[88:148]);incoming=struct.unpack('<3I',m.mem_read(self.ptr(sp+0x38),12));result[4:16]=struct.pack('<3I',*[v^0x80000000 for v in incoming]);m.mem_write(r('RDX'),bytes(result))
   elif kind==8:
    pointer=self.ptr(sp+0x28);index=(pointer-self.base-0x8000)//0x100 if pointer else 0xffffffff
    self.trace(struct.pack('<2I',8,index)+bytes(m.mem_read(r('RCX'),12))+bytes(m.mem_read(r('RDX'),12))+struct.pack('<2I',r('XMM2')&0xffffffff,r('XMM3')&0xffffffff)+bytes(m.mem_read(sp+0x30,4))+bytes(m.mem_read(self.ptr(sp+0x38),4)))
    answer=struct.unpack_from('<I',f,956)[0]
   else:
    self.trace(struct.pack('<I',9)+bytes(m.mem_read(r('RCX'),12))+bytes(m.mem_read(r('RDX'),12))+struct.pack('<2I',r('XMM2')&0xffffffff,r('R9')&0xffffffff)+b''.join(bytes(m.mem_read(sp+o,1)) for o in (0x28,0x30,0x38)))
    answer=struct.unpack_from('<I',f,960)[0]
  # Allocator release has no numerical side effect; original branch still runs.
  m.reg_write(x.UC_X86_REG_RAX,int(answer));m.reg_write(x.UC_X86_REG_RIP,self.ptr(sp));m.reg_write(x.UC_X86_REG_RSP,sp+8)
 def evaluate_scene(self,f):
  self.digest=14695981039346656037;self.fixture=f
  for address,data in ((0x147b2982c,f[964:968]),(0x14805f0e0,f[968:972]),(0x147b2467c,f[972:973]),(0x147b2466c,f[973:974]),(0x147b24671,f[976:977]),(0x147b24684,f[984:988]),(0x14805f068,bytes(4))):self.map(address,data)
  self.write(self.base+0x5000,'<I',struct.unpack_from('<I',f,980)[0])
  # Parent setup intentionally clears context. Preserve the identity and query
  # byte at the function entry, after its standard wire setup.
  import unicorn as uc
  def entry(m,a,size,_):
   self.write(self.base+0x5000,'<I',struct.unpack_from('<I',f,980)[0]);self.write(self.sp+0x30,'<B',bool(struct.unpack_from('<I',f,336)[0]&2))
  hook=self.m.hook_add(uc.UC_HOOK_CODE,entry,begin=0x14414c470,end=0x14414c470)
  modified=bytearray(f);struct.pack_into('<I',modified,336,struct.unpack_from('<I',f,336)[0]&1)
  try:answer=super().evaluate_observation(bytes(modified))
  finally:self.m.hook_del(hook)
  return answer+struct.pack('<Q',self.digest)
