"""Actual current aircraft attached-source aggregators and fire-node producer."""
import hashlib,struct
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from engine_oracle import EngineOracle
class AircraftAuxiliaryOracle(EngineOracle):
 def __init__(self,repo,binary):
  self.ranges={};super().__init__(repo,binary);self.map(self.base+0x40000,bytes(0x20000));md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a in (0x1430fd120,0x1430f8260,0x140e5dd60):
   end=self.pe.function(a)[1];self.ranges[a]=end;code=self.pe.read(a,end-a);self.map(a,code);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest()
   for ins in md.disasm(code,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      at=ins.address+ins.size+op.mem.disp;n=max(16,op.size);self.map(at,self.pe.read(at,n) if self.pe.offset(at) is not None else bytes(n))
  self.callback=self.base+0x5f000;self.map(self.callback,b'\xc3');self.m.hook_add(uc.UC_HOOK_CODE,self.child,begin=self.callback,end=self.callback)
 def guard(self,m,address,size,_):
  if address==getattr(self,'callback',None) or any(a<=address<e for a,e in self.ranges.items()):return
  return super().guard(m,address,size,_)
 def child(self,m,address,size,_):
  instance=m.reg_read(x.UC_X86_REG_RCX);index=struct.unpack('<I',m.mem_read(instance+8,4))[0]
  m.mem_write(m.reg_read(x.UC_X86_REG_RDX),self.fixture[272+index*60:332+index*60])
  sp=m.reg_read(x.UC_X86_REG_RSP);m.reg_write(x.UC_X86_REG_RAX,m.reg_read(x.UC_X86_REG_RDX));m.reg_write(x.UC_X86_REG_RIP,struct.unpack('<Q',m.mem_read(sp,8))[0]);m.reg_write(x.UC_X86_REG_RSP,sp+8)
 def evaluate(self,f):
  self.fixture=f;word=lambda at:struct.unpack_from('<I',f,at)[0]
  unit,fm,model,holder,matrices,bones,objects,vt,array,result,query=(self.base+n for n in (0x40000,0x48000,0x50000,0x51000,0x52000,0x53000,0x54000,0x55000,0x56000,0x57000,0x58000))
  self.m.mem_write(unit,bytes(0x1e000));self.write(vt+0x108,'<Q',self.callback);self.write(vt+0x70,'<Q',self.callback)
  for j in range(4):self.write(objects+j*32,'<QI',vt,j);self.write(array+j*8,'<Q',objects+j*32)
  self.m.mem_write(result,b'\xa5'*180);self.m.mem_write(query,f[24:36]);answers=[]
  for which,a in enumerate((0x1430fd120,0x1430f8260)):
   container=holder+0x100*which;self.write(container+(0x50 if which==0 else 0),'<Q',array+which*16);self.write(container+(0x58 if which==0 else 0x10),'<I',word(68+which*4))
   self.entry(a,((x.UC_X86_REG_RCX,container),(x.UC_X86_REG_RDX,result+which*60),(x.UC_X86_REG_R8,query),(x.UC_X86_REG_R9,word(0))),[(0x28,'<I',word(4))])
  self.write(unit+0x3228,'<Q',fm);self.write(unit+0x1098,'<Q',model);self.write(model+0x150,'<Q',holder+0x300);self.write(holder+0x300,'<Q',holder+0x400);self.write(holder+0x420,'<Q',matrices);self.m.mem_write(holder+0x400,f[104:116])
  self.m.mem_write(fm+0x5360,bytes([word(36)&255]));self.m.mem_write(fm+0x1860,f[116:140]);self.m.mem_write(unit+0x2464,f[40:68]);self.write(unit+0x2498,'<Q',bones);self.write(unit+0x24a8,'<I',word(76));self.m.mem_write(bones,f[80:104]);self.m.mem_write(matrices,f[144:272])
  for a,at in ((0x14805f0d0,8),(0x14805f0d8,12),(0x14805f0cc,16),(0x14805f074,20)):self.map(a,f[at:at+4])
  self.entry(0x140e5dd60,((x.UC_X86_REG_RCX,unit),(x.UC_X86_REG_RDX,result+120),(x.UC_X86_REG_R8,word(0)),(x.UC_X86_REG_R9,query)),[(0x28,'<I',word(4))])
  return bytes(self.m.mem_read(result,180))
