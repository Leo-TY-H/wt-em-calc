"""Original per-target return with supplied source virtuals and cached visibility.

Records, poses and terrain answers are supplied inputs. Signature requests and
virtual call order are compared byte-for-byte through a deterministic digest.
"""
import hashlib,struct
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from radar_observation_gates_oracle import RadarGateOracle
RANGES={0x14413b820:0x14413cd6c,0x14413de20:0x14413ffae}
class RadarSourceOracle(RadarGateOracle):
 def __init__(self,repo,binary):
  self.source_services={0x22001f208:1,0x22001f250:2,0x22001f238:3,0x14348cf60:4,0x22001f268:5,0x22001f260:6,0x22001f210:7};super().__init__(repo,binary);md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a,e in RANGES.items():
   if self.pe.function(a)!=(a,e):raise ValueError('Radar source boundary')
   code=self.pe.read(a,e-a);self.map(a,code);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest()
   for ins in md.disasm(code,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      at=ins.address+ins.size+op.mem.disp;n=max(16,op.size);self.map(at,self.pe.read(at,n) if self.pe.offset(at) is not None else bytes(n))
  for a in self.source_services:self.map(a,b'\xc3')
 def guard(self,m,address,size,_):
  if address in self.source_services or any(a<=address<e for a,e in RANGES.items()):return
  return super().guard(m,address,size,_)
 def trace(self,data):
  for b in data:self.digest=((self.digest^b)*1099511628211)&0xffffffffffffffff
 def service(self,m,address,size,_):
  if address not in self.source_services:return super().service(m,address,size,_)
  kind=self.source_services[address];self.trace(struct.pack('<I',kind));sp=m.reg_read(x.UC_X86_REG_RSP);ptr=lambda a:struct.unpack('<Q',m.mem_read(a,8))[0];f=self.fixture
  if kind==1:
   self.trace(struct.pack('<III',m.reg_read(x.UC_X86_REG_RDX)&0xffffffff,m.reg_read(x.UC_X86_REG_R8)&0xffffffff,m.reg_read(x.UC_X86_REG_XMM3)&0xffffffff));m.reg_write(x.UC_X86_REG_XMM0,struct.unpack_from('<I',f,728)[0])
  elif kind==2:self.trace(struct.pack('<I',m.reg_read(x.UC_X86_REG_R8)&0xffffffff));m.mem_write(m.reg_read(x.UC_X86_REG_RDX),f[812:836])
  elif kind==3:
   time=m.reg_read(x.UC_X86_REG_XMM1)&0xffffffff;self.trace(struct.pack('<I',time));at=732 if time==struct.unpack_from('<I',f,704)[0] else 772;m.mem_write(m.reg_read(x.UC_X86_REG_R8),f[at:at+12]);m.mem_write(m.reg_read(x.UC_X86_REG_R9),f[at+28:at+40]);m.mem_write(ptr(sp+0x28),f[at+12:at+28])
  elif kind==4:self.trace(bytes(m.mem_read(m.reg_read(x.UC_X86_REG_RCX),12)));m.mem_write(m.reg_read(x.UC_X86_REG_RDX),f[868:872]);m.reg_write(x.UC_X86_REG_RAX,bool(struct.unpack_from('<I',f,864)[0]))
  elif kind==5:m.reg_write(x.UC_X86_REG_XMM0,struct.unpack_from('<I',f,860)[0])
  elif kind==6:m.mem_write(m.reg_read(x.UC_X86_REG_RDX),f[836:860])
  else:
   request=struct.pack('<I',m.reg_read(x.UC_X86_REG_R9)&0xffffffff)+bytes(m.mem_read(sp+0x28,4))+bytes(m.mem_read(sp+0x30,4))+bytes(m.mem_read(ptr(sp+0x38),48))+bytes(m.mem_read(ptr(sp+0x40),16))+bytes(m.mem_read(ptr(sp+0x48),12))+b''.join(bytes(m.mem_read(sp+k,4)) for k in (0x50,0x58,0x60,0x68));self.trace(request)
   record=bytearray(f[936:996])
   if struct.unpack_from('<I',f,1000)[0]:record[4:16]=struct.pack('<3I',*[v^0x80000000 for v in struct.unpack('<3I',m.mem_read(ptr(sp+0x38),12))])
   m.mem_write(m.reg_read(x.UC_X86_REG_RDX),bytes(record));at=ptr(sp+0x40)+12;value=struct.unpack('<f',m.mem_read(at,4))[0]*struct.unpack_from('<f',f,996)[0];m.mem_write(at,struct.pack('<f',value))
  self.return_from_service()
 def evaluate(self,f):
  if len(f)!=1088:raise ValueError('Radar source wire')
  self.fixture=f;self.digest=14695981039346656037;self.fused=bool(struct.unpack_from('<I',f,724)[0]);props,gates,query,obj,out,seen,masks=(self.base+n for n in (0x1000,0x2000,0x3000,0x8000,0x9000,0xa000,0xb000))
  self.m.mem_write(props,f[:336]);self.m.mem_write(gates,f[336:444]);self.m.mem_write(query,bytes(0x170));self.write(query,'<QQI',0,obj,struct.unpack_from('<I',f,708)[0]);self.write(query+0x18,'<QI',masks,struct.unpack_from('<I',f,916)[0]);self.m.mem_write(masks,f[920:936]);self.m.mem_write(query+0x28,f[700:708]);self.m.mem_write(query+0x30,f[444:700]);self.write(query+0x130,'<QQ',props,gates);self.m.mem_write(query+0x140,f[1024:1056]);self.m.mem_write(query+0x160,bytes([bool(struct.unpack_from('<I',f,712)[0]),bool(struct.unpack_from('<I',f,716)[0])]))
  self.write(obj,'<Q',obj+0x100)
  for address,kind in self.source_services.items():
   if address>=self.base:self.write(obj+0x100+address-self.base-0x1f200,'<Q',address)
  self.m.mem_write(out-16,b'\xa5'*84);self.m.mem_write(seen,f[1004:1012]);self.map(0x14808d908,f[872:876]);self.map(0x14808da38,f[1012:1013]);self.map(0x14808da3c,f[1016:1024]);self.map(0x14808da44,f[1056:1057]);self.map(0x14808da4c,f[720:721])
  for j in range(5):self.map(0x14808d914+j*32,f[876+j*4:880+j*4]);self.map(0x14808d91c+j*32,f[896+j*4:900+j*4])
  self.map(0x14808da54,struct.pack('<I',1));self.map(0x148039ea0,bytes(4))
  self.m.mem_write(self.sp,bytes(0x100));self.write(self.sp,'<Q',self.stop)
  for reg,v in ((x.UC_X86_REG_RCX,query),(x.UC_X86_REG_RDX,out),(x.UC_X86_REG_R8,seen),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(reg,v)
  self.m.emu_start(0x14413de20,self.stop,count=500000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Radar source instruction budget')
  if bytes(self.m.mem_read(out-16,16))!=b'\xa5'*16 or bytes(self.m.mem_read(out+52,16))!=b'\xa5'*16:raise ValueError('Radar source canary')
  return bytes(self.m.mem_read(out,52))+bytes(self.m.mem_read(seen,8))+struct.pack('<IQ',0 if self.m.reg_read(x.UC_X86_REG_RAX)&255 else 1,self.digest)
