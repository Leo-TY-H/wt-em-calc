"""Current RocketGun mass/offset and external drag leaves; actual instructions."""
import hashlib,struct
import capstone as cs
from unicorn import x86_const as x
from native_oracle import Oracle
RANGES={0x1413ef750:0x1413ef8e2,0x1413ef900:0x1413ef925}
class CmLoadoutMassOracle(Oracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary);self.hashes={};md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a,e in RANGES.items():
   code=self.pe.read(a,e-a);self.map(a,code);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest()
   for ins in md.disasm(code,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      p=ins.address+ins.size+op.mem.disp;n=max(16,op.size);self.map(p,self.pe.read(p,n) if self.pe.offset(p) is not None else bytes(n))
  self.map(self.base+0x20000,bytes(0x7000));self.map(0x147ba34f0,bytes(0xd0))
 def guard(self,m,a,size,_):
  if any(lo<=a<hi for lo,hi in RANGES.items()):return
  return super().guard(m,a,size,_)
 def evaluate(self,f):
  if len(f)!=96:raise ValueError('Mass wire')
  word=lambda o:struct.unpack_from('<I',f,o)[0];gun,params,entry,indirect,pool,resource,out=(self.base+n for n in (0x20000,0x21000,0x22000,0x23000,0x24000,0x25000,0x26000));self.m.mem_write(self.base+0x20000,bytes(0x7000));self.write(gun+0x3d8,'<Q',params);self.write(gun+0x2c2,'<B',word(0));self.write(params+0x4c8,'<B',word(4));self.write(gun+0x5b9,'<B',word(8));self.write(gun+0x2c0,'<h',struct.unpack_from('<i',f,12)[0]);self.m.mem_write(params+0x9c,f[16:20]);flags=word(20);self.m.mem_write(resource+4,f[24:28]);self.m.mem_write(params+0x4a8,f[28:32]);self.m.mem_write(params+0x4b8,f[32:36]);self.m.mem_write(params+0x4ac,f[36:48]);self.m.mem_write(gun+0x98,f[48:96]);self.write(params+0xb0,'<I',9 if flags&4 else 1)
  if flags&4:self.write(params+0xb8,'<Q',indirect);self.write(indirect,'<Q',entry if flags&1 else 0)
  else:self.write(params+0xb8,'<Q',entry if flags&1 else 0)
  selected=1|(0x80000000 if flags&16 else 0);self.write(entry,'<2I',selected if not(flags&8) else 2,selected if flags&8 else 0xffffffff);self.write(0x147ba34f0,'<Q',pool);self.write(0x147ba3558,'<Q',pool);self.write(pool+8,'<Q',resource)
  values=[]
  for a in RANGES:
   self.m.mem_write(self.sp,bytes(128));self.write(self.sp,'<Q',self.stop)
   for r,v in ((x.UC_X86_REG_RCX,gun),(x.UC_X86_REG_RDX,out),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(r,v)
   self.m.emu_start(a,self.stop,count=3000)
   if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Mass instruction budget')
   values.append(mass:=self.m.reg_read(x.UC_X86_REG_XMM0)&0xffffffff)
  return struct.pack('<II',0,values[0])+bytes(self.m.mem_read(out,12))+struct.pack('<I',values[1])
