"""Current complete attachment helper/getter/builder-provider instructions.

Native scalar cosine/sine execute in isolated private test-process pages.
Virtual animation/capacity/availability getters are explicit supplied services;
clock selection executes its original inlined branches over supplied globals.
"""
import hashlib,struct
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from native_oracle import Oracle
from native_power_windows import NativePower
RANGES={0x14144a020:0x14144ab98,0x141448ff0:0x14144a012,0x141436160:0x1414361ae}
SERVICES={0x146c70360:1,0x146c6fc60:2,0x22001f220:3,0x22001f230:4,0x22001f240:5}
class CmAttachmentOracle(Oracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary);self.math=NativePower(self.pe);self.map(self.base+0x20000,bytes(0x20000));self.hashes={}
  md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a,e in RANGES.items():
   data=self.pe.read(a,e-a);self.map(a,data);self.hashes[hex(a)]=hashlib.sha256(data).hexdigest()
   for ins in md.disasm(data,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      addr=ins.address+ins.size+op.mem.disp;n=max(16,op.size);self.map(addr,self.pe.read(addr,n) if self.pe.offset(addr) is not None else bytes(n))
  # The launch provider passes the 48-byte identity frame at 1472a91f4 by address (lea at
  # 14143618e); the operand scan above maps only its first 16 bytes, so map all of it.
  self.map(0x1472a91f4,self.pe.read(0x1472a91f4,48))
  for a in SERVICES:self.map(a,b'\xc3');self.m.hook_add(uc.UC_HOOK_CODE,self.service,begin=a,end=a)
  for a in (0x141449eb5,0x141449f72):self.m.hook_add(uc.UC_HOOK_CODE,self.time_event,begin=a,end=a)
 def guard(self,m,address,size,_):
  if address in SERVICES or any(a<=address<e for a,e in RANGES.items()):return
  return super().guard(m,address,size,_)
 def time_event(self,m,address,size,_):self.events.append(6)
 def service(self,m,address,size,_):
  event=SERVICES[address];self.events.append(event)
  if event in (1,2):
   value=struct.unpack('<f',struct.pack('<I',m.reg_read(x.UC_X86_REG_XMM0)&0xffffffff))[0];answer=self.math.scalar('cos' if event==1 else 'sin',value,self.dispatch);m.reg_write(x.UC_X86_REG_XMM0,struct.unpack('<I',struct.pack('<f',answer))[0])
  elif event==3:m.reg_write(x.UC_X86_REG_RAX,int(bool(self.word(12)&32)))
  elif event==4:m.reg_write(x.UC_X86_REG_RAX,self.word(24 if self.capacities==0 else 28));self.capacities+=1
  else:
   if m.reg_read(x.UC_X86_REG_RDX)&255!=1:raise ValueError('Attachment available getter argument')
   offsets=(32,36,80);m.reg_write(x.UC_X86_REG_RAX,self.word(offsets[min(self.available,2)]));self.available+=1
  sp=m.reg_read(x.UC_X86_REG_RSP);m.reg_write(x.UC_X86_REG_RIP,struct.unpack('<Q',m.mem_read(sp,8))[0]);m.reg_write(x.UC_X86_REG_RSP,sp+8)
 def evaluate_attachment(self,f):
  self.word=lambda n:struct.unpack_from('<I',f,n)[0];kind=self.word(0);self.dispatch=self.word(4);flags=self.word(12);self.events=[];self.capacities=self.available=0
  result=bytearray(f[736:784])
  if kind==1:
   value=self.math.scalar('cos',struct.unpack_from('<f',f,8)[0],self.dispatch);struct.pack_into('<f',result,0,value);self.events=[1]
  else:
   gun,owner,container,slot,out,caller,hook,emitters,interface,gvt,ivt,world,network,optional=(self.base+n for n in (0x20000,0x22000,0x25000,0x26000,0x27000,0x28000,0x29000,0x2a000,0x2b000,0x2c000,0x2d000,0x30000,0x32000,0x34000))
   self.m.mem_write(self.base+0x20000,bytes(0x20000));self.write(gun,'<Q',gvt);self.write(gvt+0xd8,'<Q',0x22001f230);self.write(gvt+0xb8,'<Q',0x22001f240)
   self.write(gun+8,'<Q',owner);self.write(owner+0x10c0,'<Q',container);self.write(container+0x1c8,'<Q',slot);self.write(container+0x1d8,'<I',int(bool(flags&1)));self.m.mem_write(slot+0x114,f[8:12])
   self.m.mem_write(gun+0x98,f[96:336]);self.m.mem_write(gun+0x188,f[432:480]);self.m.mem_write(gun+0x1b8,f[384:432]);self.write(gun+0x1e8,'<Q',emitters);self.write(gun+0x1f8,'<I',self.word(20));self.m.mem_write(emitters,f[544:736])
   self.m.mem_write(caller,f[336:384]);self.m.mem_write(hook,f[480:544]);self.write(gun+0x248,'<Q',hook if flags&2 else 0)
   self.write(gun+0x4a0,'<Q',interface if flags&16 else 0);self.write(interface,'<Q',ivt);self.write(ivt+0x20,'<Q',0x22001f220);self.write(gun+0x479,'<B',int(bool(flags&64)));self.m.mem_write(gun+0x30c,f[64:68]);self.m.mem_write(gun+0x4d4,f[68:72])
   self.map(0x147bbe898,struct.pack('<Q',world));self.map(0x147b96d30,struct.pack('<Q',network if f[72] else 0));self.map(0x147baa34b,f[73:75]);self.write(world+0x410,'<Q',optional if f[75] else 0);self.write(optional+0x5e9,'<B',f[76]);self.m.mem_write(world+0x2e0,f[40:48]);self.m.mem_write(network+0x70,f[48:56]);self.m.mem_write(optional+0x638,f[56:64])
   self.m.mem_write(out-16,b'\xa5'*16+bytes(result)+b'\xa5'*16);self.m.mem_write(self.sp,bytes(0x100));self.write(self.sp,'<Q',self.stop)
   if kind==0:
    regs=((x.UC_X86_REG_RCX,out),(x.UC_X86_REG_RDX,gun),(x.UC_X86_REG_R8,slot if flags&1 else 0));start=0x14144a020
   elif kind==2:
    regs=((x.UC_X86_REG_RCX,gun),(x.UC_X86_REG_RDX,out),(x.UC_X86_REG_R8,caller),(x.UC_X86_REG_R9,int(bool(flags&8))));self.write(self.sp+0x28,'<I',self.word(16));self.write(self.sp+0x30,'<B',int(bool(flags&4)));start=0x141448ff0
   elif kind==3:
    regs=((x.UC_X86_REG_RCX,0),(x.UC_X86_REG_RDX,out),(x.UC_X86_REG_R8,gun),(x.UC_X86_REG_R9,self.word(16)));start=0x141436160
   else:raise ValueError('Attachment fixture kind')
   for reg,value in (*regs,(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(reg,value)
   self.m.emu_start(start,self.stop,count=30000)
   if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Attachment instruction budget')
   if bytes(self.m.mem_read(out-16,16))!=b'\xa5'*16 or bytes(self.m.mem_read(out+48,16))!=b'\xa5'*16:raise ValueError('Attachment output canary')
   result=bytes(self.m.mem_read(out,48))
  code=0
  for event in self.events:code=(code<<4)|event
  return struct.pack('<I',0)+bytes(result)+struct.pack('<IQ',len(self.events),code)
