"""Execute the current radar-guidance source virtual and scalar emitter."""
import hashlib,struct
import capstone as cs
from unicorn import x86_const as x
from radar_frame_oracle import RadarFrameOracle
RANGES={0x145523700:0x1455239e3,0x1455261b0:0x145526275}
class RadarEmitterOracle(RadarFrameOracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary);md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a,e in RANGES.items():
   if self.pe.function(a)!=(a,e):raise ValueError('Radar emitter boundary changed')
   data=self.pe.read(a,e-a);self.map(a,data);self.hashes[hex(a)]=hashlib.sha256(data).hexdigest()
   for ins in md.disasm(data,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      at=ins.address+ins.size+op.mem.disp;n=max(16,op.size);self.map(at,self.pe.read(at,n) if self.pe.offset(at) is not None else bytes(n))
 def guard(self,m,address,size,_):
  if any(a<=address<e for a,e in RANGES.items()):return
  return super().guard(m,address,size,_)
 def evaluate_emitter(self,f):
  if len(f)!=1168:raise ValueError('Emitter wire')
  word=lambda at:struct.unpack_from('<I',f,at)[0];self.fused=bool(word(1160));props,obj,incoming,result=(self.base+n for n in (0x1000,0x8000,0x9000,0xa000))
  self.m.mem_write(props,bytes(0x80)+f[:1032]);self.m.mem_write(props+0x20,f[1136:1140]);self.m.mem_write(obj,bytes(0x200));self.write(obj+0xc8,'<Q',props);self.m.mem_write(obj+0xd4,f[1132:1136]);self.m.mem_write(obj+0xe0,f[1032:1120]);self.m.mem_write(incoming,f[1120:1132]);self.m.mem_write(result-16,b'\xa5'*92)
  self.map(0x14805f1f4,f[1148:1152]);self.map(0x14805f1fc,f[1152:1156]);self.map(0x147b24671,f[1156:1157]);self.m.mem_write(self.sp,bytes(0x100));self.write(self.sp,'<Q',self.stop);self.m.mem_write(self.sp+0x28,f[1144:1148])
  for reg,v in ((x.UC_X86_REG_RCX,props+0x80),(x.UC_X86_REG_RDX,obj+0xe0),(x.UC_X86_REG_R8,incoming),(x.UC_X86_REG_R9,word(1140)),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(reg,v)
  self.m.emu_start(0x145523700,self.stop,count=100000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Emitter instruction budget')
  scalar=struct.pack('<I',self.m.reg_read(x.UC_X86_REG_XMM0)&0xffffffff)
  self.m.mem_write(self.sp,bytes(0x100));self.write(self.sp,'<Q',self.stop);self.m.mem_write(self.sp+0x28,f[1144:1148]);self.write(self.sp+0x38,'<Q',incoming)
  for reg,v in ((x.UC_X86_REG_RCX,obj),(x.UC_X86_REG_RDX,result),(x.UC_X86_REG_R8,0),(x.UC_X86_REG_R9,word(1140)),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(reg,v)
  self.m.emu_start(0x1455261b0,self.stop,count=100000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Emitter wrapper instruction budget')
  if bytes(self.m.mem_read(result-16,16))!=b'\xa5'*16 or bytes(self.m.mem_read(result+60,16))!=b'\xa5'*16:raise ValueError('Emitter canary')
  return scalar+bytes(self.m.mem_read(result,60))+bytes(4)
