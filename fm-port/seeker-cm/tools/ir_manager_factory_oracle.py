"""Original prelaunch constructor/commands, flight factory and activation."""
import hashlib,struct
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from designation_oracle import DesignationOracle
RANGES={0x14402a7f0:0x14402a9bb,0x14402add0:0x14402afde,0x14402b030:0x14402b449,0x14402c760:0x14402cb59,0x143668160:0x143668168,0x143666d20:0x143666e81,0x143666960:0x143666d1d,0x14414c270:0x14414c465}
class IrFactoryOracle(DesignationOracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary);md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a,e in RANGES.items():
   code=self.pe.read(a,e-a);self.map(a,code);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest()
   for ins in md.disasm(code,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      p=ins.address+ins.size+op.mem.disp;n=max(16,op.size);self.map(p,self.pe.read(p,n) if self.pe.offset(p) is not None else bytes(n))
  self.map(0x14734c508,self.pe.read(0x14734c508,200));self.map(0x22001f100,b'\xc3');self.m.hook_add(uc.UC_HOOK_CODE,self.allocator,begin=0x22001f100,end=0x22001f100)
 def guard(self,m,a,size,_):
  if a==0x22001f100 or any(lo<=a<hi for lo,hi in RANGES.items()):return
  return super().guard(m,a,size,_)
 def allocator(self,m,a,size,_):
  requested=m.reg_read(x.UC_X86_REG_RDX)&0xffffffff
  if requested==0x118:out=self.base+0x4000
  elif requested==0x268:out=self.base+0x5000
  else:raise ValueError('Factory allocation size')
  m.reg_write(x.UC_X86_REG_RAX,out);self.return_from_service()
 def run_entry(self,entry,args):
  self.m.mem_write(self.sp,bytes(0x100));self.write(self.sp,'<Q',self.stop)
  for reg,value in ((x.UC_X86_REG_RCX,args[0]),(x.UC_X86_REG_RDX,args[1]),(x.UC_X86_REG_R8,args[2]),(x.UC_X86_REG_R9,args[3]),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(reg,value)
  self.m.emu_start(entry,self.stop,count=200000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Factory original instruction budget')
 def evaluate_factory(self,f):
  word=lambda o:struct.unpack_from('<I',f,o)[0];flight,allocator,pre,out,context,view,records,activation=(self.base+n for n in (0x1000,0x3000,0x4000,0x5000,0x6000,0x7000,0x8000,0x9000))
  self.m.mem_write(flight,f[:880]);self.write(allocator,'<Q',allocator+0x100);self.write(allocator+0x118,'<Q',0x22001f100);self.m.mem_write(pre,f[880:1160]);self.m.mem_write(out,f[1160:1776]);self.m.mem_write(activation,f[1776:1792]);self.m.mem_write(context,bytes(0x100));self.m.mem_write(context+0x84,f[1792:1848]);self.m.mem_write(context+0xcc,f[2196:2198]);self.write(view,'<QQ',records,word(2168));self.m.mem_write(records,f[1848:2168])
  for address,data in ((0x147b29468,f[2180:2184]),(0x147b29470,f[2184:2188]),(0x147b24674,f[2188:2192]),(0x147b24688,f[2192:2196])):self.map(address,data)
  self.run_entry(0x14402a7f0,(flight,allocator,0,0))
  if word(2172)&4:self.m.mem_write(pre+0x58,f[968:972]);self.m.mem_write(pre+0x110,f[1152:1153])
  if word(2172)&1:self.run_entry(0x14402add0,(pre,view,context,0))
  if word(2172)&2:self.run_entry(0x14402b030,(pre,bool(word(2176)),view,context+0x84))
  self.run_entry(0x14402c760,(pre,allocator,0,0));self.run_entry(0x143668160,(out,activation,0,0))
  a=bytearray(self.m.mem_read(pre,280));b=bytearray(self.m.mem_read(out,616))
  for offset in (0x50,0x70,0xd8):value=struct.unpack_from('<Q',a,offset)[0];struct.pack_into('<Q',a,offset,value-flight+0x10000000)
  for offset in (0xc8,0xe0,0x148,0x1d0,0x218,0x228,0x260):value=struct.unpack_from('<Q',b,offset)[0];struct.pack_into('<Q',b,offset,value-flight+0x10000000)
  return bytes(a)+struct.pack('<I',0x88)+bytes(b)+bytes(4)
