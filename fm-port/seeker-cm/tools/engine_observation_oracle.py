"""Current complete engine-observation selector; only mutex calls supplied."""
import hashlib,struct
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from native_oracle import Oracle
START,END=0x140e5c900,0x140e5cddc
class EngineObservationOracle(Oracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary);self.map(self.base+0x20000,bytes(0x60000));self.services={};code=self.pe.read(START,END-START);self.map(START,code);self.hashes={hex(START):hashlib.sha256(code).hexdigest()}
  md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True;iats={}
  for ins in md.disasm(code,START):
   for op in ins.operands:
    if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
     addr=ins.address+ins.size+op.mem.disp;n=max(16,op.size);self.map(addr,self.pe.read(addr,n) if self.pe.offset(addr) is not None else bytes(n))
     if ins.mnemonic=='call' and addr not in iats:
      index=len(self.services)+1;service=self.base+0x1f200+index*16;self.services[service]=index;iats[addr]=service;self.map(service,b'\xc3');self.m.hook_add(uc.UC_HOOK_CODE,self.service,begin=service,end=service)
  for addr,service in iats.items():self.map(addr,struct.pack('<Q',service))
 def guard(self,m,a,size,_):
  if START<=a<END or a in self.services:return
  return super().guard(m,a,size,_)
 def service(self,m,a,size,_):
  self.events=(self.events<<4)|self.services[a];sp=m.reg_read(x.UC_X86_REG_RSP);m.reg_write(x.UC_X86_REG_RIP,struct.unpack('<Q',m.mem_read(sp,8))[0]);m.reg_write(x.UC_X86_REG_RSP,sp+8)
 def evaluate_observation(self,f):
  word=lambda n:struct.unpack_from('<I',f,n)[0];count=word(136);self.events=0
  if count>16 or word(148)>4 or word(152)>4:raise ValueError('Observation fixture domain')
  unit,fm,world,network,lock,extra,cache,engines,owner,output=(self.base+n for n in (0x20000,0x26000,0x28000,0x29000,0x2a000,0x36000,0x37000,0x38000,0x40000,0x2f000))
  self.m.mem_write(self.base+0x20000,bytes(0x60000));self.write(unit+0x3228,'<Q',fm);self.write(fm+0x55a0,'<Q',owner);self.write(owner+0x25f78,'<I',count);self.write(unit+0x58,'<B',f[129]);self.m.mem_write(unit+0x4220,f[80:112]);self.m.mem_write(unit+0x4284,f[112:128])
  for j in range(count):
   e=engines+j*256;self.write(owner+0x25f80+j*8,'<Q',e);self.m.mem_write(e+0x28,f[j*4:j*4+4]);self.write(e+0xbc,'<B',f[64+j])
  self.map(0x147bbe898,struct.pack('<Q',world));self.map(0x147b96d30,struct.pack('<Q',network if f[128] else 0));self.map(0x147b2964c,bytes([f[131]]));self.write(network+0x60,'<B',f[130]);self.write(world+0x660,'<Q',lock if f[132] else 0);self.write(world+0xf3,'<B',f[133])
  table=self.base+0x2e000;self.write(world+0x350,'<Q',table);self.write(world+0x360,'<I',word(148));self.write(extra+0xcf0,'<Q',cache);self.write(extra+0xd00,'<I',word(152));self.m.mem_write(cache,f[156:220])
  for j in range(4):
   node=unit if j==word(144) else self.base+0x30000+j*4096
   self.write(table+j*8,'<Q',node);self.write(node+0xf98,'<Q',extra if f[134] else 0)
  self.m.mem_write(output,f[220:300]);self.m.mem_write(self.sp,bytes(0x100));self.write(self.sp,'<Q',self.stop)
  for r,v in ((x.UC_X86_REG_RCX,unit),(x.UC_X86_REG_RDX,word(140)),(x.UC_X86_REG_R8,output),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(r,v)
  self.m.emu_start(START,self.stop,count=20000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Observation instruction budget')
  return bytes(self.m.mem_read(output,80))+struct.pack('<2I',self.events,0)
