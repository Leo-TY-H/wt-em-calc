"""Original mesh-node bbox and part-direction, with explicit pose source."""
import hashlib,struct
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from native_oracle import Oracle
RANGES={0x143634dc0:0x14363553b,0x1432f4270:0x1432f434f,0x1432f4650:0x1432f49d1,0x144153f10:0x1441541df}
class IrAircraftGeometryOracle(Oracle):
 def __init__(self,repo,binary):
  self.services={0x22001f100,0x22001f110};super().__init__(repo,binary);self.hashes={};md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a,e in RANGES.items():
   code=self.pe.read(a,e-a);self.map(a,code);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest()
   for ins in md.disasm(code,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      p=ins.address+ins.size+op.mem.disp;n=max(16,op.size);self.map(p,self.pe.read(p,n) if self.pe.offset(p) is not None else bytes(n))
  self.map(0x14733aa18,self.pe.read(0x14733aa18,24))
  for a in self.services:self.map(a,b'\xc3')
  self.m.hook_add(uc.UC_HOOK_CODE,self.service)
 def guard(self,m,a,size,_):
  if a in self.services or any(lo<=a<hi for lo,hi in RANGES.items()):return
  return super().guard(m,a,size,_)
 def service(self,m,a,size,_):
  if a not in self.services:return
  sp=m.reg_read(x.UC_X86_REG_RSP);pointer=lambda off:struct.unpack('<Q',m.mem_read(sp+off,8))[0]
  if a==0x22001f100:
   m.mem_write(m.reg_read(x.UC_X86_REG_R8),self.fixture[12:24]);m.mem_write(m.reg_read(x.UC_X86_REG_R9),self.fixture[24:36]);m.mem_write(pointer(0x28),self.fixture[36:52])
  else:m.mem_write(m.reg_read(x.UC_X86_REG_RDX),self.fixture[52:76])
  m.reg_write(x.UC_X86_REG_RIP,pointer(0));m.reg_write(x.UC_X86_REG_RSP,sp+8)
 def setup(self):
  self.m.mem_write(self.sp,bytes(0x100));self.write(self.sp,'<Q',self.stop);self.m.reg_write(x.UC_X86_REG_RSP,self.sp);self.m.reg_write(x.UC_X86_REG_MXCSR,0x1f80)
 def run(self,entry):
  self.m.emu_start(entry,self.stop,count=100000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Aircraft geometry instruction budget')
 def evaluate_geometry(self,f):
  self.fixture=f;word=lambda o:struct.unpack_from('<I',f,o)[0];context,resource,desc,matrix,state,out,source,origin=(self.base+n for n in (0x1000,0x2000,0x3000,0x4000,0x5000,0x6000,0x7000,0x8000))
  self.m.mem_write(context,bytes(0x100));self.m.mem_write(resource,bytes(0x100));self.m.mem_write(desc,bytes(0x200));flags=word(140)
  self.write(context,'<Q',resource if flags&1 else 0);self.write(context+0x10,'<QI',matrix,1);self.write(context+0x20,'<QI',state,bool(flags&4));self.write(resource+0x78,'<Q',desc);self.write(desc+4,'<II',0x100,bool(flags&2));node=desc+0x100
  self.write(node+3,'<B',word(128)&255);self.m.mem_write(node+8,f[52:76]);self.m.mem_write(node+0x20,f[76:80]);self.write(node+0x38,'<I',word(136));self.m.mem_write(matrix,f[80:128]);self.write(state+5,'<B',word(132)&255)
  self.setup();self.m.reg_write(x.UC_X86_REG_RCX,context);self.m.reg_write(x.UC_X86_REG_RDX,out);self.m.reg_write(x.UC_X86_REG_R8,0);self.run(0x143634dc0);bounds=bytes(self.m.mem_read(out,24))
  self.write(source,'<Q',source+0x100);self.write(source+0x138,'<Q',0x22001f100);self.write(source+0x150,'<Q',0x22001f110);self.m.mem_write(origin,f[:12]);self.setup()
  for reg,v in ((x.UC_X86_REG_RCX,origin),(x.UC_X86_REG_RDX,source),(x.UC_X86_REG_XMM2,0),(x.UC_X86_REG_R9,0)):self.m.reg_write(reg,v)
  self.write(self.sp+0x28,'<Q',out+32);self.write(self.sp+0x30,'<Q',out+44);self.run(0x144153f10)
  return bounds+bytes(self.m.mem_read(out+32,16))+bytes(4)
