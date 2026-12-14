"""Full original prelaunch parent with real designation helpers and supplied seeker."""
import hashlib,struct
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from ir_world_designation_oracle import IrWorldDesignationOracle
START,END=0x14402b450,0x14402c755
class IrPrelaunchOracle(IrWorldDesignationOracle):
 def __init__(self,repo,binary):
  self.services={0x144151df0,0x22001f100};super().__init__(repo,binary);code=self.pe.read(START,END-START);self.map(START,code);self.hashes[hex(START)]=hashlib.sha256(code).hexdigest();md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for ins in md.disasm(code,START):
   for op in ins.operands:
    if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
     p=ins.address+ins.size+op.mem.disp;n=max(16,op.size);self.map(p,self.pe.read(p,n) if self.pe.offset(p) is not None else bytes(n))
  for a in self.services:self.map(a,b'\xc3')
  # Native relative jump table used by the prelaunch state switch.
  for ins in md.disasm(code,START):
   # Two tables: 18 entries through r8 at 14734c5d0 (14402bd0f) and 4 through rax at 14734c618.
   if ins.mnemonic=='lea' and '[rip' in ins.op_str:
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      p=ins.address+ins.size+op.mem.disp
      if self.pe.offset(p) is not None and self.pe.offset(p+95) is not None:self.map(p,self.pe.read(p,96))
  self.m.hook_add(uc.UC_HOOK_CODE,self.service)
 def guard(self,m,a,size,_):
  if a in self.services or START<=a<END:return
  return super().guard(m,a,size,_)
 def ptr(self,a):return struct.unpack('<Q',self.m.mem_read(a,8))[0]
 def trace(self,data):
  for value in data:self.digest=((self.digest^value)*1099511628211)&0xffffffffffffffff
 def service(self,m,a,size,_):
  if a not in self.services:return
  sp=m.reg_read(x.UC_X86_REG_RSP);r=lambda n:m.reg_read(getattr(x,'UC_X86_REG_'+n));f=self.fixture;answer=0
  if a==0x22001f100:self.trace(struct.pack('<I',1));answer=struct.unpack_from('<I',f,940)[0]
  else:
   if self.calls>=5:raise ValueError('Prelaunch callback bound')
   state=r('RCX');properties=self.ptr(state);raw=bytearray(m.mem_read(state,104));raw[:8]=bytes(8)
   designation=bytearray(m.mem_read(r('R9'),28));designation[1:4]=bytes(3)
   self.trace(struct.pack('<2I',2,properties-self.base-0x1000)+bytes(raw)+bytes(m.mem_read(self.ptr(sp+0x28),44))+bytes(m.mem_read(self.ptr(sp+0x30),44))+struct.pack('<I',r('R8')&0xffffffff)+bytes(designation))
   self.trace(bytes(m.mem_read(sp+0x38,1))+bytes(m.mem_read(sp+0x40,1))+bytes(m.mem_read(sp+0x48,4))+bytes(m.mem_read(self.ptr(sp+0x50),1))+bytes(m.mem_read(sp+0x90,4)))
   at=1300+self.calls*232;self.calls+=1;row=f[at:at+232];image=bytearray(row[:104]);image[:8]=struct.pack('<Q',properties);m.mem_write(state,bytes(image))
   for offset,data in ((0x50,row[228:229]),(0x58,row[124:125]),(0x60,row[104:112]),(0x68,row[112:124]),(0x70,row[140:144]),(0x78,row[156:157]),(0x80,row[160:164]),(0x88,row[144:156])):m.mem_write(self.ptr(sp+offset),data)
  m.reg_write(x.UC_X86_REG_RAX,answer);m.reg_write(x.UC_X86_REG_RIP,self.ptr(sp));m.reg_write(x.UC_X86_REG_RSP,sp+8)
 def evaluate_prelaunch(self,f):
  if len(f)!=2460:raise ValueError('Prelaunch wire size')
  self.fixture=f;self.digest=14695981039346656037;self.calls=0;word=lambda o:struct.unpack_from('<I',f,o)[0]
  flight,state,context,view,records,provider=(self.base+n for n in (0x1000,0x3000,0x4000,0x5000,0x6000,0x7000))
  self.m.mem_write(flight,f[:532]);self.m.mem_write(state,f[532:812]);self.write(state+0x50,'<Q',flight);self.write(state+0x70,'<Q',flight+word(812))
  self.m.mem_write(context,bytes(0x100));self.write(context,'<I',word(944));self.write(context+8,'<Q',provider+0x100);self.write(provider+0x100,'<Q',provider if word(936) else 0);self.write(provider,'<Q',provider+0x200);self.write(provider+0x240,'<Q',0x22001f100)
  self.write(context+0x10,'<Q',view);self.write(view,'<QQ',records,word(1276));self.write(view+0x18,'<I',word(948));self.m.mem_write(records,f[956:1276]);self.m.mem_write(context+0x4c,f[816:872]);self.m.mem_write(context+0x84,f[872:928]);self.m.mem_write(context+0x48,f[928:932]);self.m.mem_write(context+0xbc,f[932:933]);self.m.mem_write(context+0xcc,f[952:953])
  for address,data in ((0x147b29468,f[1280:1284]),(0x147b2946c,f[1284:1288]),(0x147b24674,f[1288:1292]),(0x147b2467c,f[1292:1293]),(0x147b2466c,f[1293:1294]),(0x147b24688,f[1296:1300])):self.map(address,data)
  self.setup();self.m.reg_write(x.UC_X86_REG_RCX,state);self.m.reg_write(x.UC_X86_REG_RDX,context);self.run(START)
  result=bytearray(self.m.mem_read(state,280));offset=self.ptr(state+0x70)-flight;result[0x50:0x58]=f[612:620];result[0x70:0x78]=bytes(8)
  return bytes(result)+struct.pack('<IQI',offset,self.digest,0)
