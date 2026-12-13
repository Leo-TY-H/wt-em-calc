"""Original current shell-grid bind, update and cell-order compaction.

Allocator callbacks provide bounded storage only. All node/list/actor mutations
execute original instructions. Physical addresses normalize to logical actor IDs.
"""
import hashlib,struct
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from native_oracle import Oracle
RANGES={0x1405f11b0:0x1405f14e7,0x1405f14f0:0x1405f160f,0x1403373f0:0x140337482,0x140337490:0x14033758b,0x1405f2f70:0x1405f3364,0x1405f2cd0:0x1405f2e1c}
class CmLifecycleGridOracle(Oracle):
 def __init__(self,repo,binary):
  self.services={0x140338020:1,0x140337990:2,0x146c783f0:3,0x22001f100:4,0x22001f110:5,0x22001f120:6}
  super().__init__(repo,binary);self.hashes={};md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a,e in RANGES.items():
   code=self.pe.read(a,e-a);self.map(a,code);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest()
   for ins in md.disasm(code,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      p=ins.address+ins.size+op.mem.disp;n=max(op.size,16);self.map(p,self.pe.read(p,n) if self.pe.offset(p) is not None else bytes(n))
  self.map(self.base+0x20000,bytes(0x50000));self.m.hook_add(uc.UC_HOOK_CODE,self.service)
  for p in self.services:self.map(p,b'\xc3')
  self.write(self.base+0x6f058,'<Q',self.base+0x6e000);self.m.mem_write(self.base+0x6e000,struct.pack('<Q',self.base+0x6d000)*512);self.m.reg_write(x.UC_X86_REG_GS_BASE,self.base+0x6f000)
  self.write(self.base+0x6d008,'<B',1);self.write(self.base+0x6d160,'<Q',self.base+0x6c000);self.write(self.base+0x6c000,'<Q',self.base+0x6b000)
  self.write(self.base+0x6b040,'<Q',0x22001f100);self.write(self.base+0x6b038,'<Q',0x22001f110);self.write(self.base+0x6b030,'<Q',0x22001f120)
  # Allocator global used by native shrinking; derive the address from code.
  for ins in md.disasm(self.pe.read(0x1405f3262,7),0x1405f3262):
   self.map(ins.address+ins.size+ins.operands[1].mem.disp,struct.pack('<Q',self.base+0x6c000))
 def guard(self,m,a,size,_):
  if a in self.services or any(lo<=a<hi for lo,hi in RANGES.items()):return
  return super().guard(m,a,size,_)
 def service(self,m,a,size,_):
  if a not in self.services:return
  k=self.services[a];rcx=m.reg_read(x.UC_X86_REG_RCX);rdx=m.reg_read(x.UC_X86_REG_RDX);r8=m.reg_read(x.UC_X86_REG_R8)
  if k==1:
   if rdx>64:raise ValueError('Grid reserve bound')
   self.write(rcx+12,'<I',rdx)
  elif k==2:
   if rdx>64:raise ValueError('Grid scratch bound')
   self.write(rcx,'<Q',self.base+0x40000);self.write(rcx+12,'<I',rdx)
  elif k==3:
   if r8>2048:raise ValueError('Grid copy bound')
   m.mem_write(rcx,bytes(m.mem_read(rdx,r8)));m.reg_write(x.UC_X86_REG_RAX,rcx)
  elif k==5:m.reg_write(x.UC_X86_REG_RAX,0 if self.fail_shrink else rdx)
  elif k==6:m.reg_write(x.UC_X86_REG_RAX,int(not self.fail_shrink))
  sp=m.reg_read(x.UC_X86_REG_RSP);m.reg_write(x.UC_X86_REG_RIP,struct.unpack('<Q',m.mem_read(sp,8))[0]);m.reg_write(x.UC_X86_REG_RSP,sp+8)
 def call(self,start,rcx,rdx=0,r8=0,xmm3=0):
  self.m.mem_write(self.sp,bytes(256));self.write(self.sp,'<Q',self.stop)
  for reg,v in ((x.UC_X86_REG_RCX,rcx),(x.UC_X86_REG_RDX,rdx),(x.UC_X86_REG_R8,r8),(x.UC_X86_REG_XMM3,xmm3),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(reg,v)
  self.m.emu_start(start,self.stop,count=100000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Grid original instruction budget')
 def evaluate(self,f):
  if len(f)!=1032:raise ValueError('Grid wire')
  word=lambda o:struct.unpack_from('<I',f,o)[0];count=word(0);self.fail_shrink=bool(word(4))
  if count>32:raise ValueError('Grid commands')
  self.m.mem_write(self.base+0x20000,bytes(0x30000));grids=[self.base+0x20000,self.base+0x22000];pools=[self.base+0x28000,self.base+0x29000];actors=[self.base+0x30000+i*256 for i in range(16)]
  for grid,pool in zip(grids,pools):
   self.write(grid,'<QIff',11,15,30720.,0.);self.write(grid+0x1020,'<QII',pool,1,1);self.write(pool,'<i',-1)
   for i in range(256):cell=grid+0x18+i*16;self.write(cell,'<qii',grid+0x1020-cell,0,0)
  for i in range(count):
   at=8+i*32;op,actor,g=struct.unpack_from('<3I',f,at)
   if actor>=16 or g>=2:raise ValueError('Grid command selector')
   p=actors[actor];position=self.base+0x48000;self.m.mem_write(position,f[at+12:at+28]);radius=word(at+24)
   if op in (0,1):self.call(0x1405f11b0,p+0x38,grids[g] if op==0 else 0,position,radius)
   elif op==2:self.call(0x1405f2f70,grids[g])
   elif op==4:self.call(0x1405f2cd0,grids[g])
   else:raise ValueError('Fixture operation not in original domain')
  result=bytearray(8368);at=16
  for grid,pool in zip(grids,pools):
   actual,n,cap=struct.unpack('<QII',self.m.mem_read(grid+0x1020,16))
   if n>64:raise ValueError('Grid result bound')
   struct.pack_into('<II',result,at,n,cap);result[at+8:at+12]=self.m.mem_read(grid+0x10,4);at+=16
   for i in range(256):result[at+i*8:at+i*8+8]=self.m.mem_read(grid+0x20+i*16,8)
   at+=2048;data=bytearray(self.m.mem_read(actual,n*32))
   for i in range(n):
    key=struct.unpack_from('<Q',data,i*32+16)[0]
    if key:struct.pack_into('<Q',data,i*32+16,actors.index(key)+1)
   result[at:at+len(data)]=data;at+=2048
  for p in actors:
   grid,index=struct.unpack('<QI',self.m.mem_read(p+0x38,12));struct.pack_into('<II',result,at,grids.index(grid)+1 if grid else 0,index);at+=8
  return bytes(result)
