"""Current common and rocket launch-record builder; resolved attachment input.

Original count and zero-extra-rate methods execute. The attachment provider is
supplied, and optional auxiliary serialization is absent in this boundary.
"""
import hashlib,struct
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from native_oracle import Oracle
RANGES={0x1414361b0:0x1414374d0,0x14143bec0:0x14143bed7,0x1413efa20:0x1413efa2f,0x1413f0e20:0x1413f0e36,0x1414377f6:0x14143791c}
ATTACHMENT=0x141436160
class LaunchRecordOracle(Oracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary);self.map(self.base+0x20000,bytes(0x30000));self.hashes={};self.attachment_calls=0
  md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a,e in RANGES.items():
   code=self.pe.read(a,e-a);self.map(a,code);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest()
   for ins in md.disasm(code,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      addr=ins.address+ins.size+op.mem.disp;n=max(16,op.size);self.map(addr,self.pe.read(addr,n) if self.pe.offset(addr) is not None else bytes(n))
  for vt,size in ((0x146da8458,0x270),(0x146d9ebc8,0x38)):self.map(vt,self.pe.read(vt,size))
  self.map(ATTACHMENT,b'\xc3');self.m.hook_add(uc.UC_HOOK_CODE,self.attachment,begin=ATTACHMENT,end=ATTACHMENT)
  for a in (0x147bac950,0x147bac9b8):self.map(a,bytes(0x68))
 def guard(self,m,address,size,_):
  if address==ATTACHMENT or any(a<=address<e for a,e in RANGES.items()):return
  return super().guard(m,address,size,_)
 def attachment(self,m,address,size,_):
  self.attachment_calls+=1;self.m.mem_write(m.reg_read(x.UC_X86_REG_RDX),self.fixture[84:132])
  sp=m.reg_read(x.UC_X86_REG_RSP);m.reg_write(x.UC_X86_REG_RIP,struct.unpack('<Q',m.mem_read(sp,8))[0]);m.reg_write(x.UC_X86_REG_RSP,sp+8)
 def evaluate_record(self,f):
  self.fixture=f;self.attachment_calls=0;word=lambda n:struct.unpack_from('<I',f,n)[0];floats=lambda n:struct.unpack_from('<3f',f,n)
  if f[156:168]!=bytes(12):raise ValueError('Current gun extra angular-rate provider is exactly zero')
  gun,owner,props,builder,context,record,model=(self.base+n for n in (0x20000,0x22000,0x24000,0x28400,0x28600,0x29000,0x30000))
  self.m.mem_write(self.base+0x20000,bytes(0x30000));self.write(gun+8,'<Q',owner);self.write(gun+0x3d8,'<Q',props)
  fake=self.base+0x28000;self.write(fake+0x268,'<Q',0x1413efa20);self.write(fake+0xd8,'<Q',0x1413f0e20);self.write(gun,'<Q',0x146da8458 if f[10] else fake)
  self.write(gun+0x10,'<I',word(12));self.write(gun+0x18,'<H',word(16)&0xffff);self.write(gun+0x2c0,'<H',word(28)&0xffff);self.write(gun+0x49c,'<I',word(20));self.write(gun+0x529,'<B',f[8]);self.write(props+0x9c,'<I',word(32))
  self.m.mem_write(gun+0x98,f[168:204]);self.m.mem_write(gun+0x44c,f[204:216])
  self.write(owner+0x60,'<B',f[4]);self.write(owner+0x8c,'<H',0);self.write(owner+0x94,'<I',0x8001);self.write(owner+0xd08,'<Q',model)
  self.write(model+0x8870,'<3d',*floats(132));self.write(model+0x15e0,'<3d',*floats(132));self.write(model+0x15b0,'<3d',*floats(216))
  self.m.mem_write(context,f[228:232]);self.write(context+4,'<B',f[6]);self.m.mem_write(context+8,f[36:84]);self.m.mem_write(context+0x38,f[144:156]);self.write(context+0x44,'<B',f[5]);self.write(context+0x48,'<i',0);self.m.mem_write(context+0x4c,f[236:240]);self.m.mem_write(context+0x50,f[232:236]);self.write(context+0x68,'<B',f[7])
  group=props+0xb0+(f[6]>>4)*0xa0;count=(f[6]&15)+1;array=self.base+0x26000;entry=self.base+0x27000
  self.write(group,'<I',count)
  if count>=9:self.write(group+8,'<Q',array)
  else:array=group+8
  for i in range(count):self.write(array+i*8,'<Q',entry)
  self.write(entry,'<II',word(24),0xffffffff)
  for a in (0x147bac950,0x147bac9b8):self.map(a,bytes(0x68))
  identity=word(24);index=identity&0x7fffffff
  if index>=128:raise ValueError('Fixture registry domain')
  registry=0x147bac9b8 if identity&0x80000000 else 0x147bac950;slots=self.base+0x2a000
  self.write(registry,'<Q',slots);self.write(registry+0x60,'<I',128 if f[11] else 0);self.write(slots+index*8,'<Q',self.base+0x2c000)
  self.write(builder,'<Q',0x146d9ebc8);self.map(0x147b202b8,f[:4]);self.m.mem_write(record,f[240:488]);self.m.mem_write(self.sp,bytes(0x100));self.write(self.sp,'<Q',self.stop)
  if f[9]&2:
   scratch=self.base+0x16000;self.m.mem_write(scratch+0x88,f[240:488]);self.map(0x148036120,f[240+0x90:240+0x98]);self.m.reg_write(x.UC_X86_REG_RSP,scratch)
   self.m.emu_start(0x1414377f6,0x14143791c,count=1000)
   if self.m.reg_read(x.UC_X86_REG_RIP)!=0x14143791c:raise ValueError('Record initialization budget')
   self.m.mem_write(record,bytes(self.m.mem_read(scratch+0x88,248)))
  for reg,v in ((x.UC_X86_REG_RCX,builder),(x.UC_X86_REG_RDX,gun),(x.UC_X86_REG_R8,context),(x.UC_X86_REG_R9,record),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(reg,v)
  self.m.emu_start(0x14143bec0 if f[9]&1 else 0x1414361b0,self.stop,count=30000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Launch record instruction budget')
  if self.attachment_calls!=1:raise ValueError('Attachment provider count')
  return bytes(self.m.mem_read(0x147b202b8,4))+bytes(self.m.mem_read(record,248))
