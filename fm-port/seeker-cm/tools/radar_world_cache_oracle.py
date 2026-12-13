"""Original cache consumer with deterministic supplied ray and allocator."""
import hashlib,struct
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from native_oracle import Oracle
START,END=0x14413ffb0,0x144140313
class RadarCacheOracle(Oracle):
 def __init__(self,repo,binary):
  self.services={0x1413d97b0,0x144147470,0x22001f318};super().__init__(repo,binary);data=self.pe.read(START,END-START);self.map(START,data);self.hashes={hex(START):hashlib.sha256(data).hexdigest()};md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  if self.pe.function(START)!=(START,END):raise ValueError('Radar cache boundary')
  for ins in md.disasm(data,START):
   for op in ins.operands:
    if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
     at=ins.address+ins.size+op.mem.disp;n=max(16,op.size);self.map(at,self.pe.read(at,n) if self.pe.offset(at) is not None else bytes(n))
  for a in self.services:self.map(a,b'\xc3')
  self.write(self.base+0x8018,'<Q',0x22001f318);self.write(self.base+0x8100,'<Q',self.base+0x8000);self.m.hook_add(uc.UC_HOOK_CODE,self.service)
 def guard(self,m,address,size,_):
  if START<=address<END or address in self.services:return
  return super().guard(m,address,size,_)
 def ptr(self,at):return struct.unpack('<Q',self.m.mem_read(at,8))[0]
 def service(self,m,address,size,_):
  if address not in self.services:return
  sp=m.reg_read(x.UC_X86_REG_RSP);answer=0
  if address==0x22001f318:answer=struct.unpack_from('<I',self.fixture,36)[0]
  elif address==0x1413d97b0:
   self.calls+=1;answer=struct.unpack_from('<I',self.fixture,68)[0]&255;m.mem_write(self.ptr(sp+0x38),self.fixture[72:76]);m.mem_write(self.ptr(sp+0x40),self.fixture[76:80])
  else:
   cache,pos,entry=[m.reg_read(r) for r in (x.UC_X86_REG_RCX,x.UC_X86_REG_RDX,x.UC_X86_REG_R8)];count=struct.unpack('<I',m.mem_read(cache,4))[0];old=cache+8 if count<5 else self.ptr(cache+8);index=(pos-old)//48
   if count>=8 or not 0<=index<=count:raise ValueError('Cache insertion bound')
   rows=bytearray(m.mem_read(old,count*48));rows[index*48:index*48]=m.mem_read(entry,48);new=cache+8 if count+1<5 else self.base+0x6000
   m.mem_write(new,bytes(rows));self.write(cache,'<I',count+1)
   if count+1>=5:self.write(cache+8,'<Q',new)
   answer=new+index*48
  m.reg_write(x.UC_X86_REG_RAX,answer);m.reg_write(x.UC_X86_REG_RIP,self.ptr(sp));m.reg_write(x.UC_X86_REG_RSP,sp+8)
 def evaluate(self,f):
  if len(f)!=512:raise ValueError('Cache wire')
  self.fixture=f;self.calls=0;word=lambda at:struct.unpack_from('<I',f,at)[0];cache,origin,direction,out=(self.base+n for n in (0x4000,0x7000,0x7020,0x7040));count=word(16)
  self.m.mem_write(cache,bytes(0xd8));self.write(cache,'<I',count);self.m.mem_write(cache+0xc8,f[:16]);storage=cache+8 if count<5 else self.base+0x6000
  if count>=5:self.write(cache+8,'<Q',storage)
  if count:self.m.mem_write(storage,f[96:96+count*48])
  self.m.mem_write(origin,f[44:56]);self.m.mem_write(direction,f[56:68]);self.m.mem_write(out,f[84:92]);self.map(0x14808da4d,bytes([bool(word(20))]));self.m.mem_write(self.sp,bytes(0x100));self.write(self.sp,'<Q',self.stop)
  self.m.mem_write(self.sp+0x28,f[480:484]);self.m.mem_write(self.sp+0x30,f[40:44]);self.write(self.sp+0x38,'<Q',self.base+0x8100 if word(24) else 0);self.m.mem_write(self.sp+0x40,f[484:488]);self.write(self.sp+0x48,'<QQ',out,out+4)
  for reg,v in ((x.UC_X86_REG_RCX,cache if word(28) else 0),(x.UC_X86_REG_RDX,word(32)),(x.UC_X86_REG_R8,origin),(x.UC_X86_REG_R9,direction),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(reg,v)
  self.m.emu_start(START,self.stop,count=100000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Cache instruction budget')
  n=struct.unpack('<I',self.m.mem_read(cache,4))[0];storage=cache+8 if n<5 else self.ptr(cache+8);rows=bytearray(f[96:480]);rows[:n*48]=self.m.mem_read(storage,n*48)
  return struct.pack('<I',n)+bytes(rows)+struct.pack('<I',self.m.reg_read(x.UC_X86_REG_RAX)&255)+bytes(self.m.mem_read(out,8))+struct.pack('<II',self.calls,0)
