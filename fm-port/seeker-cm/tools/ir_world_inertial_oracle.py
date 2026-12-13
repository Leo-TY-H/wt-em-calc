"""Current original INS projection/update and deterministic noise startup."""
import hashlib,struct
import capstone as cs
from unicorn import x86_const as x
from filter_oracle import FilterOracle
RANGES={0x14550ab90:0x14550afd1,0x14550b4f0:0x14550bef7,0x143580e30:0x14358114c}
class IrInertialOracle(FilterOracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary);self.map(self.base+0x20000,bytes(0x20000));md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a,e in RANGES.items():
   code=self.pe.read(a,e-a);self.map(a,code);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest()
   for ins in md.disasm(code,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      addr=ins.address+ins.size+op.mem.disp;n=max(16,op.size);self.map(addr,self.pe.read(addr,n) if self.pe.offset(addr) is not None else bytes(n))
  self.map(0x148053f60,bytes(0x3848));self.map(0x147b24688,bytes(4))
 def guard(self,m,a,size,_):
  if any(lo<=a<hi for lo,hi in RANGES.items()):return
  return super().guard(m,a,size,_)
 def setup(self):self.m.mem_write(self.sp,bytes(0x180));self.write(self.sp,'<Q',self.stop);self.m.reg_write(x.UC_X86_REG_RSP,self.sp);self.m.reg_write(x.UC_X86_REG_MXCSR,0x1f80)
 def run(self,entry):
  self.m.emu_start(entry,self.stop,count=100000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Inertial instruction budget')
 def initialize_noise(self,seed):
  self.setup();self.m.reg_write(x.UC_X86_REG_RCX,seed);self.run(0x143580e30)
  return b''.join(bytes(self.m.mem_read(a,n)) for a,n in ((0x148053f60,2056),(0x148054770,2056),(0x148054f80,4112),(0x148055f90,6168)))
 def evaluate_inertial(self,f):
  if len(f)!=604:raise ValueError('Inertial wire size')
  word=lambda o:struct.unpack_from('<I',f,o)[0]
  if word(252)>4:raise ValueError('Record fixture bound')
  self.initialize_noise(word(228));props,state,view,records,inputs,out=(self.base+n for n in (0x20000,0x21000,0x22000,0x23000,0x24000,0x25000))
  self.m.mem_write(props,f[:20]);self.write(state,'<Q',props);self.m.mem_write(state+8,f[20:64]);self.write(view,'<QI',records,word(252));self.m.mem_write(view+0x10,f[64:104]);self.m.mem_write(records,f[256:576]);self.m.mem_write(inputs,f[104:252]);self.m.mem_write(out,bytes(128));self.m.mem_write(out+44,f[232:252]);self.m.mem_write(inputs+0x100,f[576:604]);self.map(0x147b24688,f[224:228])
  self.setup()
  for reg,value in ((x.UC_X86_REG_RCX,inputs),(x.UC_X86_REG_RDX,inputs+28),(x.UC_X86_REG_R8,state+8),(x.UC_X86_REG_XMM3,word(600))):self.m.reg_write(reg,value)
  for offset,pointer in ((0x28,inputs+0x100),(0x30,inputs+0x10c),(0x38,out+68),(0x40,out+80),(0x48,out+92),(0x50,out+96)):self.write(self.sp+offset,'<Q',pointer)
  self.run(0x14550ab90);valid=self.m.reg_read(x.UC_X86_REG_RAX)&255;self.write(out+64,'<I',valid)
  self.setup();flags=word(168)
  for reg,value in ((x.UC_X86_REG_RCX,state),(x.UC_X86_REG_RDX,view),(x.UC_X86_REG_R8,inputs),(x.UC_X86_REG_R9,inputs+12)):self.m.reg_write(reg,value)
  for offset,pointer in ((0x28,inputs+28),(0x38,inputs+40),(0x40,inputs+52),(0x68,inputs+76),(0x70,inputs+88),(0xa0,out+44),(0xa8,out+52)):self.write(self.sp+offset,'<Q',pointer)
  for offset,value in ((0x30,bool(flags&1)),(0x48,bool(flags&2)),(0x60,bool(flags&4))):self.write(self.sp+offset,'<B',value)
  for offset,source in ((0x50,172),(0x58,176),(0x78,204),(0x80,208),(0x88,212),(0x90,216),(0x98,220)):self.m.mem_write(self.sp+offset,f[source:source+4])
  self.run(0x14550b4f0)
  if struct.unpack('<Q',self.m.mem_read(state,8))[0]!=props:raise ValueError('Navigation property pointer changed')
  return bytes(self.m.mem_read(state+8,44))+bytes(self.m.mem_read(out+44,56))+struct.pack('<I',1)
