import hashlib,struct
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from native_oracle import Oracle
RANGES={0x14147cfb0:0x14147d319,0x146c04a90:0x146c04aa7,0x141c62180:0x141c621af}
class InventoryOracle(Oracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary);self.hashes={};self.map(self.base+0x20000,bytes(0x50000));md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a,e in RANGES.items():
   code=self.pe.read(a,e-a);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest();self.map(a,code)
   for ins in md.disasm(code,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      addr=ins.address+ins.size+op.mem.disp;n=max(op.size,16);self.map(addr,self.pe.read(addr,n) if self.pe.offset(addr) is not None else bytes(n))
  self.map(0x14144d6d0,b'\xc3');self.m.hook_add(uc.UC_HOOK_CODE,self.damage,begin=0x14144d6d0,end=0x14144d6d0)
  for a in (0x147bac950,0x147bac9b8):self.map(a,bytes(0x68));self.write(a,'<Q',self.base+0x58000);self.write(a+0x60,'<I',128)
  self.map(0x147bbe898,struct.pack('<Q',self.base+0x60000));self.write(self.base+0x60400,'<Q',self.base+0x61000)
 def guard(self,m,address,size,_):
  if address==0x14144d6d0 or any(a<=address<e for a,e in RANGES.items()):return
  return super().guard(m,address,size,_)
 def damage(self,m,address,size,_):
  i=(m.reg_read(x.UC_X86_REG_RCX)-self.base-0x24000)//0x1000;value=struct.unpack_from('<I',self.fixture,4+i*160+8)[0];self.damage_calls+=1
  sp=m.reg_read(x.UC_X86_REG_RSP);m.reg_write(x.UC_X86_REG_RAX,value);m.reg_write(x.UC_X86_REG_RIP,struct.unpack('<Q',m.mem_read(sp,8))[0]);m.reg_write(x.UC_X86_REG_RSP,sp+8)
 def run_entry(self,address,args):
  self.m.mem_write(self.sp,bytes(0x100));self.write(self.sp,'<Q',self.stop)
  for reg,v in ((x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80),*args):self.m.reg_write(reg,v)
  self.m.emu_start(address,self.stop,count=100000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Original instruction budget')
 def evaluate_inventory(self,f):
  self.fixture=f;self.damage_calls=0;word=lambda off:struct.unpack_from('<I',f,off)[0];signed=lambda off:struct.unpack_from('<i',f,off)[0]
  controller,container,array=(self.base+n for n in (0x20000,0x21000,0x22000))
  self.write(controller+0x338,'<Q',container);self.write(container+0x150,'<QI',array,word(0));self.m.mem_write(self.base+0x58000,bytes(128*8))
  for i in range(4):
   at=4+i*160;gun,params,owner,optional=(self.base+n for n in (0x24000+i*0x1000,0x28000+i*0x1000,0x30000+i*0x4000,0x41000+i*0x1000))
   self.write(array+i*8,'<Q',gun if word(at) else 0);self.write(gun,'<Q',0x146da8458 if word(at+4) else 0);self.write(gun+8,'<Q',owner);self.write(gun+0x3d8,'<Q',params);self.write(gun+0x2c0,'<h',signed(at+40))
   self.m.mem_write(params,bytes(0x400));self.write(params+0x1a,'<BB',word(at+12),word(at+16));self.write(params+0xa8,'<I',word(at+44));self.write(owner+0x90,'<II',word(at+20),word(at+24));self.write(owner+0x3258,'<i',signed(at+36));self.write(owner+0xf98,'<Q',optional if word(at+28) else 0);self.m.mem_write(optional+0x1d8,bytes([0x80 if word(at+32) else 0]))
   for j in range(4):
    g=at+48+j*28;group=params+0xb0+j*0xa0;index=i*4+j;ref=self.base+0x46000+index*16;asset=self.base+0x50000+index*0x800;pattern=self.base+0x48000+i*0x1000+j*0x100
    self.write(group,'<I',word(g+24));self.write(group+8,'<Q',pattern if word(g+24)>=9 else ref);self.write(pattern,'<Q',ref)
    self.write(group+0x84,'<i',signed(g));self.write(group+0x8c,'<ii',signed(g+4),signed(g+8))
    self.write(ref,'<Ii',index|(0x80000000 if i%2 else 0),-1);self.write(self.base+0x58000+index*8,'<Q',asset if word(g+12) else 0)
    self.m.mem_write(asset+0x5f4,bytes([word(g+16)]));self.m.mem_write(asset+0x3f4,f[g+20:g+24])
  result=self.base+0x10000;self.m.mem_write(result,b'\xa5'*12)
  self.run_entry(0x14147cfb0,((x.UC_X86_REG_RCX,controller),(x.UC_X86_REG_RDX,result),(x.UC_X86_REG_R8,result+4)))
  self.m.mem_write(self.base+0x61000+0xcdc,f[644:648]);self.run_entry(0x141c62180,((x.UC_X86_REG_RCX,word(648)),))
  return bytes(self.m.mem_read(result,8))+bytes(self.m.mem_read(self.base+0x61000+0xcdc,4))
