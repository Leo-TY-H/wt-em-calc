"""Original current aircraft history sampler and source narrowing wrapper."""
import hashlib,struct
import capstone as cs
from unicorn import x86_const as x
from ir_world_shell_oracle import IrShellOracle
RANGES={0x140e4b220:0x140e4bed8,0x140fce150:0x140fce1af}
class IrAircraftPoseOracle(IrShellOracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary);md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a,e in RANGES.items():
   code=self.pe.read(a,e-a);self.map(a,code);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest()
   for ins in md.disasm(code,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      p=ins.address+ins.size+op.mem.disp;n=max(16,op.size);self.map(p,self.pe.read(p,n) if self.pe.offset(p) is not None else bytes(n))
 def guard(self,m,a,size,_):
  if any(lo<=a<hi for lo,hi in RANGES.items()):return
  return super().guard(m,a,size,_)
 def evaluate_aircraft_pose(self,f):
  word=lambda o:struct.unpack_from('<I',f,o)[0];self.dispatch=word(276);self.sin_calls=self.status_calls=0
  if not 1<=word(264)<=word(268)<=4:raise ValueError('Aircraft pose corpus history domain')
  unit,records,out,iface,vtable=(self.base+n for n in (0x20000,0x27000,0x28000,0x29000,0x2a000));sub=unit+0x50;self.m.mem_write(unit,bytes(0x5000));self.m.mem_write(records,f[:256]);self.m.mem_write(out,bytes(96));self.write(sub,'<Q',vtable);self.write(vtable+0x88,'<Q',0x140e4b220);self.write(iface+0x28,'<Q',unit)
  self.write(sub+0x4c38,'<QQ',records,records+word(268)*64);self.write(sub+0x4e90,'<QQQ',records+word(256)*64,records+word(260)*64,word(264))
  time=struct.unpack_from('<f',f,272)[0]
  for entry in (0x140e4b220,0x140fce150):
   self.m.mem_write(self.sp,bytes(0x100));self.write(self.sp,'<Q',self.stop)
   direct=entry==0x140e4b220;target=out if direct else out+52;self.write(self.sp+0x28,'<Q',out+36 if direct else target+24)
   for reg,v in ((x.UC_X86_REG_RCX,sub if direct else iface),(x.UC_X86_REG_XMM1,struct.unpack('<Q',struct.pack('<d',time))[0] if direct else word(272)),(x.UC_X86_REG_R8,target),(x.UC_X86_REG_R9,out+24 if direct else target+12),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(reg,v)
   self.m.emu_start(entry,self.stop,count=50000)
   if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Aircraft pose instruction budget')
  return bytes(self.m.mem_read(out,96))
