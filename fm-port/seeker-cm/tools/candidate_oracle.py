import hashlib,struct
import capstone as cs
from unicorn import x86_const as x
from finite_oracle import FiniteOracle
START,END=0x14414ba40,0x14414c26c
class CandidateOracle(FiniteOracle):
 def __init__(self,repo,binary):
  self.target_services={0x22001f210:4,0x22001f238:1,0x22001f250:2,0x22001f260:3}
  super().__init__(repo,binary);code=self.pe.read(START,END-START);self.map(START,code);self.hashes[hex(START)]=hashlib.sha256(code).hexdigest()
  md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for ins in md.disasm(code,START):
   for op in ins.operands:
    if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
     a=ins.address+ins.size+op.mem.disp;n=max(op.size,16);self.map(a,self.pe.read(a,n) if self.pe.offset(a) is not None else bytes(n))
  for a in self.target_services:self.map(a,b'\xc3')
 def guard(self,m,address,size,_):
  if address in self.target_services or START<=address<END:return
  return super().guard(m,address,size,_)
 def trace(self,data):
  for b in data:self.digest=((self.digest^b)*1099511628211)&0xffffffffffffffff
 def service(self,m,address,size,_):
  if address not in self.target_services:return super().service(m,address,size,_)
  kind=self.target_services[address];self.trace(struct.pack('<I',kind));sp=m.reg_read(x.UC_X86_REG_RSP)
  ptr=lambda a:struct.unpack('<Q',m.mem_read(a,8))[0]
  if kind==1:
   self.trace(struct.pack('<I',m.reg_read(x.UC_X86_REG_XMM1)&0xffffffff));m.mem_write(m.reg_read(x.UC_X86_REG_R8),self.fixture[:12]);m.mem_write(m.reg_read(x.UC_X86_REG_R9),self.fixture[12:24]);m.mem_write(ptr(sp+0x28),self.fixture[24:40])
  elif kind==2:
   self.trace(struct.pack('<I',m.reg_read(x.UC_X86_REG_R8)&0xffffffff));m.mem_write(m.reg_read(x.UC_X86_REG_RDX),self.fixture[40:64])
  elif kind==3:m.mem_write(m.reg_read(x.UC_X86_REG_RDX),self.fixture[64:88])
  else:
   request=struct.pack('<I',m.reg_read(x.UC_X86_REG_R9)&0xffffffff)+bytes(m.mem_read(sp+0x28,4))+bytes(m.mem_read(sp+0x30,4))
   request+=bytes(m.mem_read(ptr(sp+0x38),48))+bytes(m.mem_read(ptr(sp+0x40),16))+bytes(m.mem_read(ptr(sp+0x48),12))
   request+=b''.join(bytes(m.mem_read(sp+o,4)) for o in (0x50,0x58,0x60,0x68));self.trace(request)
   self.signature_calls+=1
   out=bytearray(self.fixture[172:232])
   if struct.unpack_from('<I',self.fixture,236)[0]:
    values=struct.unpack('<3I',m.mem_read(ptr(sp+0x38),12));out[4:16]=struct.pack('<3I',*[v^0x80000000 for v in values])
   m.mem_write(m.reg_read(x.UC_X86_REG_RDX),bytes(out))
   a=ptr(sp+0x40)+12;old=struct.unpack('<f',m.mem_read(a,4))[0];atten=struct.unpack_from('<f',self.fixture,232)[0];m.mem_write(a,struct.pack('<f',old*atten))
  self.return_from_service()
 def evaluate_candidate(self,fixture):
  self.fixture=fixture;self.digest=14695981039346656037;self.signature_calls=0;self.fused=bool(struct.unpack_from('<I',fixture,168)[0])
  props,frame,obj,out=(self.base+n for n in (0x1000,0x9000,0x8000,0xb000))
  self.m.mem_write(props,bytes(0x100));self.m.mem_write(props,fixture[136:140]);self.m.mem_write(props+0x30,fixture[144:148]);self.m.mem_write(frame,fixture[88:136])
  self.map(0x147b24671,fixture[164:165]);self.write(obj,'<Q',obj+0x100)
  for address,kind in self.target_services.items():self.write(obj+0x100+(address-0x22001f200),'<Q',address)
  self.m.mem_write(out-16,b'\xa5'*68);self.m.mem_write(out,fixture[240:276]);self.m.mem_write(self.sp,bytes(0x100));self.write(self.sp,'<Q',self.stop)
  for off,data in ((0x28,fixture[156:160]),(0x30,fixture[160:164]),(0x38,fixture[140:144]),(0x40,fixture[148:152]),(0x48,fixture[152:156])):self.m.mem_write(self.sp+off,data)
  for off,p in ((0x50,out),(0x58,out+12),(0x60,out+16),(0x68,out+20),(0x70,out+24)):self.write(self.sp+off,'<Q',p)
  for reg,value in ((x.UC_X86_REG_RCX,self.base+0xc000),(x.UC_X86_REG_RDX,props),(x.UC_X86_REG_R8,frame),(x.UC_X86_REG_R9,obj),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(reg,value)
  self.m.emu_start(START,self.stop,count=100000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Original instruction budget')
  if bytes(self.m.mem_read(out-16,16))!=b'\xa5'*16 or bytes(self.m.mem_read(out+36,16))!=b'\xa5'*16:raise ValueError('Original output canary')
  return struct.pack('<I',self.m.reg_read(x.UC_X86_REG_RAX)&255)+bytes(self.m.mem_read(out,36))+struct.pack('<Q',self.digest)
