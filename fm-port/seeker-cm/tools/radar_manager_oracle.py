import hashlib,struct
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from radar_tracking_oracle import RadarTrackingOracle
STARTS=(0x1441585e0,0x144157d10,0x144157e00,0x1434f1ae0)
class RadarManagerOracle(RadarTrackingOracle):
 def __init__(self,repo,binary):
  self.mode_ranges={};super().__init__(repo,binary);md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a in STARTS:
   e=self.pe.function(a)[1];self.mode_ranges[a]=e;code=self.pe.read(a,e-a);self.map(a,code);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest()
   for ins in md.disasm(code,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      at=ins.address+ins.size+op.mem.disp;n=max(16,op.size);self.map(at,self.pe.read(at,n) if self.pe.offset(at) is not None else bytes(n))
  self.map(0x1441557d0,b'\xc3');self.m.hook_add(uc.UC_HOOK_CODE,self.observe,begin=0x1441557d0,end=0x1441557d0)
 def guard(self,m,address,size,_):
  if address==0x1441557d0 or any(a<=address<e for a,e in self.mode_ranges.items()):return
  return super().guard(m,address,size,_)
 def ptr(self,address):return struct.unpack('<Q',self.m.mem_read(address,8))[0]
 def trace(self,data):
  for b in data:self.digest=((self.digest^b)*1099511628211)&0xffffffffffffffff
 def observe(self,m,address,size,_):
  sp=m.reg_read(x.UC_X86_REG_RSP);state=m.reg_read(x.UC_X86_REG_RCX);channel=struct.unpack('<I',m.mem_read(sp+0x30,4))[0];collect=m.mem_read(sp+0x40,1)[0];self.calls+=1;self.trace(bytes(m.mem_read(state,88))+struct.pack('<II',channel,bool(collect)))
  if channel>1:raise ValueError('Radar observation channel')
  at=1440+channel*120;f=self.fixture
  for slot,data in ((0x48,f[at+4:at+16]),(0x50,f[at+16:at+20]),(0x58,f[at+20:at+24]),(0x60,f[at+24:at+28]),(0x68,f[at+28:at+32])):m.mem_write(self.ptr(sp+slot),data)
  m.mem_write(state+68,f[at+32:at+52]);report=self.ptr(sp+0x70);count=struct.unpack_from('<I',f,at+52)[0] if collect else 0;self.write(report,'<I',count)
  if count:m.mem_write(report+4,f[at+56:at+56+count*8])
  m.reg_write(x.UC_X86_REG_RAX,struct.unpack_from('<I',f,at)[0]);m.reg_write(x.UC_X86_REG_RIP,self.ptr(sp));m.reg_write(x.UC_X86_REG_RSP,sp+8)
 def evaluate(self,f):
  if len(f)!=1680:raise ValueError('Radar manager wire')
  self.fixture=f;self.calls=0;self.digest=14695981039346656037;word=lambda at:struct.unpack_from('<I',f,at)[0];self.radar_dispatch=word(1344)
  props,state,old,body,designation,source,out,reports=(self.base+n for n in (0x1000,0x8000,0x9000,0x9100,0xa000,0xa100,0xb000,0xb100));self.m.mem_write(props,f[:1032]);self.m.mem_write(state,f[1032:1120]);self.write(state+88,'<Q',props);self.m.mem_write(old,f[1120:1164]);self.m.mem_write(body,f[1164:1208]);self.m.mem_write(designation,f[1208:1256]);self.m.mem_write(source,f[1256:1320]);self.m.mem_write(out,f[1352:1372]+bytes(8));self.m.mem_write(reports,f[1372:1440])
  self.map(0x147b24695,f[1332:1333]);self.map(0x147b2466d,f[1336:1337]);self.map(0x147b24680,f[1340:1344]);self.map(0x147b672f8,bytes(4));self.m.mem_write(self.sp,bytes(0x100));self.write(self.sp,'<Q',self.stop)
  for slot,ptr in ((0x28,source),(0x30,old),(0x38,body),(0x60,out+20),(0x68,out),(0x70,out+8),(0x78,out+24),(0x80,reports)):self.write(self.sp+slot,'<Q',ptr)
  self.m.mem_write(self.sp+0x40,f[1324:1328]);self.write(self.sp+0x48,'<I',0xffffffff);self.m.mem_write(self.sp+0x50,f[1328:1329]);self.m.mem_write(self.sp+0x58,f[1348:1352])
  for reg,v in ((x.UC_X86_REG_RCX,state),(x.UC_X86_REG_RDX,self.base+0xc000),(x.UC_X86_REG_R8,word(1320)),(x.UC_X86_REG_R9,designation),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(reg,v)
  self.m.emu_start(0x1441585e0,self.stop,count=500000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Radar manager instruction budget')
  return bytes(self.m.mem_read(state,88))+bytes(self.m.mem_read(out,20))+struct.pack('<I',self.m.mem_read(out+20,1)[0])+bytes(self.m.mem_read(out+24,4))+bytes(self.m.mem_read(reports,68))+struct.pack('<IQI',self.calls,self.digest,0)
