"""Original aggregation with supplied per-target/terrain return records.

This validates aggregation chronology, selection and widths, not its producers.
"""
import hashlib,struct
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from native_oracle import Oracle
RANGES={0x144145740:0x14414663a,0x144146640:0x144146b42}
class RadarAggregateOracle(Oracle):
 def __init__(self,repo,binary):
  self.services={0x14413de20,0x144140320,0x144144420,0x144144700,0x146c783f0,0x1405181d0,0x146bf1478,0x22001f320,0x22001f440};super().__init__(repo,binary);self.hashes={}
  md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a,expected in list(RANGES.items()):
   actual=self.pe.function(a)
   if actual is None or actual[0]!=a:raise ValueError('Aggregation boundary missing')
   # Unwind boundary is retained and hashed; adjacent functions must not enter.
   RANGES[a]=actual[1];data=self.pe.read(a,actual[1]-a);self.map(a,data);self.hashes[hex(a)]=hashlib.sha256(data).hexdigest()
   for ins in md.disasm(data,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      at=ins.address+ins.size+op.mem.disp;n=max(16,op.size);self.map(at,self.pe.read(at,n) if self.pe.offset(at) is not None else bytes(n))
  for address in self.services:self.map(address,b'\xc3')
  self.m.reg_write(x.UC_X86_REG_GS_BASE,self.base+0x15000);self.write(self.base+0x15058,'<Q',self.base+0x15100);self.write(self.base+0x15100,'<Q',self.base+0x16000)
  self.write(self.base+0x16004,'<I',0x7fffffff);self.m.mem_write(self.base+0x16008,b'\x01');self.write(self.base+0x16160,'<Q',self.base+0x12000)
  self.write(self.base+0x12000,'<Q',self.base+0x12100);self.write(self.base+0x12140,'<Q',0x22001f440);self.write(self.base+0x11020,'<Q',0x22001f320);self.m.hook_add(uc.UC_HOOK_CODE,self.service)
 def guard(self,m,address,size,_):
  if address in self.services or any(a<=address<e for a,e in RANGES.items()):return
  return super().guard(m,address,size,_)
 def ptr(self,a):return struct.unpack('<Q',self.m.mem_read(a,8))[0]
 def service(self,m,address,size,_):
  if address not in self.services:return
  a,b,c=[m.reg_read(r) for r in (x.UC_X86_REG_RCX,x.UC_X86_REG_RDX,x.UC_X86_REG_R8)];answer=0;sp=m.reg_read(x.UC_X86_REG_RSP)
  if address==0x14413de20:
   index=(self.ptr(a+8)-self.base-0x8000)//0x100;row=self.fixture[448+index*76:524+index*76];m.mem_write(b,row[24:76]);m.mem_write(c,row[16:24]);answer=struct.unpack_from('<I',row)[0]==0
  elif address==0x22001f320:
   index=(a-self.base-0x8000)//0x100;answer=struct.unpack_from('<I',self.fixture,452+index*76)[0]
  elif address==0x1405181d0:
   if b>64:raise ValueError('Aggregation scratch capacity')
   self.write(a,'<Q',self.base+0x13000);self.write(a+20,'<I',b)
  elif address==0x146c783f0:
   if c>4096:raise ValueError('Aggregation copy bound')
   if c:m.mem_write(a,bytes(m.mem_read(b,c)))
   answer=a
  elif address in (0x144140320,0x144144700):
   out=b if address==0x144140320 else c;ground=self.fixture[412:444];image=bytearray(52)
   image[0:8]=ground[4:12];image[12:24]=ground[12:24];image[32:36]=ground[24:28];image[40:44]=ground[28:32];m.mem_write(out,bytes(image));answer=bool(ground[0])
  m.reg_write(x.UC_X86_REG_RAX,int(answer));m.reg_write(x.UC_X86_REG_RIP,self.ptr(sp));m.reg_write(x.UC_X86_REG_RSP,sp+8)
 def evaluate_aggregate(self,f):
  if len(f)!=2304:raise ValueError('Aggregate wire')
  self.fixture=f;props,gates,query,result,seen=(self.base+n for n in (0x1000,0x2000,0x3000,0x4000,0x5000));count,kind=struct.unpack_from('<2I',f,404)
  if count>24:raise ValueError('Aggregate target bound')
  self.m.mem_write(props,bytes(336));self.m.mem_write(gates,bytes(108));self.m.mem_write(query,bytes(0x180));self.m.mem_write(result,f[76:404]);self.m.mem_write(seen,f[68:76]);self.m.mem_write(query+0x100,f[20:68])
  self.write(query+8,'<QQ',self.base+0x7000,count);self.write(query+0x140,'<QQ',props,gates);self.m.mem_write(query+0x38,f[:4]);self.m.mem_write(query+0x3c,f[16:17]+f[18:19]);self.m.mem_write(props+0x3c,f[17:18]);self.m.mem_write(props+0x88,f[4:8]);self.m.mem_write(gates+0x14,f[8:12]);self.m.mem_write(gates+0x38,f[12:16])
  for j in range(count):self.write(self.base+0x7000+j*8,'<Q',self.base+0x8000+j*0x100);self.write(self.base+0x8000+j*0x100,'<Q',self.base+0x11000)
  # Canonical logical handles become temporary source pointers only during the
  # original function, then canonicalize them in the output for byte comparison.
  self.m.mem_write(self.sp,bytes(0x100));self.write(self.sp,'<Q',self.stop)
  for reg,v in ((x.UC_X86_REG_RCX,query),(x.UC_X86_REG_RDX,result),(x.UC_X86_REG_R8,seen),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(reg,v)
  self.m.emu_start(0x144146640 if kind else 0x144145740,self.stop,count=500000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Aggregation instruction budget')
  out=bytearray(self.m.mem_read(result,328));n=struct.unpack_from('<I',out,8)[0]
  for j in range(n):
   ptr=struct.unpack_from('<Q',out,16+j*16)[0]
   if self.base+0x8000<=ptr<self.base+0x9800:
    index=(ptr-self.base-0x8000)//0x100;out[16+j*16:24+j*16]=f[456+index*76:464+index*76]
  return bytes(out)+bytes(self.m.mem_read(seen,8))+struct.pack('<I',0 if self.m.reg_read(x.UC_X86_REG_RAX)&255 else 1)
