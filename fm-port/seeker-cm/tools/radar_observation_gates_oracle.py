"""Execute complete current range/Doppler/angle gates, without profiler callbacks."""
import hashlib,struct
import capstone as cs
from unicorn import UC_HOOK_CODE,x86_const as x
from radar_tracking_oracle import RadarTrackingOracle
GATE_RANGES={0x14413cd70:0x14413d249,0x14413d810:0x14413de1c}
class RadarGateOracle(RadarTrackingOracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary);md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a,e in GATE_RANGES.items():
   if self.pe.function(a)!=(a,e):raise ValueError('Radar gate boundary changed')
   data=self.pe.read(a,e-a);self.map(a,data);self.hashes[hex(a)]=hashlib.sha256(data).hexdigest()
   for ins in md.disasm(data,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      at=ins.address+ins.size+op.mem.disp;n=max(16,op.size);self.map(at,self.pe.read(at,n) if self.pe.offset(at) is not None else bytes(n))
  self.map(0x146c783f0,b'\xc3');self.m.hook_add(UC_HOOK_CODE,self.move,begin=0x146c783f0,end=0x146c783f0)
 def guard(self,m,address,size,_):
  if any(a<=address<e for a,e in GATE_RANGES.items()) or address==0x146c783f0:return
  return super().guard(m,address,size,_)
 def move(self,m,address,size,_):
  dst,src,n=[m.reg_read(r) for r in (x.UC_X86_REG_RCX,x.UC_X86_REG_RDX,x.UC_X86_REG_R8)]
  if n>16:raise ValueError('Unexpected native notch move size')
  if n:m.mem_write(dst,bytes(m.mem_read(src,n)))
  m.reg_write(x.UC_X86_REG_RAX,dst)
 def evaluate_gate(self,f):
  if len(f)!=256:raise ValueError('Gate wire size')
  props,query,result,holes=(self.base+n for n in (0x1000,0x8000,0x9000,0xa000))
  self.m.mem_write(props,f[:108]);self.m.mem_write(query,bytes(128));self.m.mem_write(result-16,b'\xa5'*52);self.m.mem_write(result,f[224:240]);self.m.mem_write(holes,f[204:220]);kind=struct.unpack_from('<I',f,200)[0]
  if kind:
   # Native scalar packet: signal endpoints/width, embedded channel properties,
   # center/window/cap, padding, hole pointer/count and reference flag.
   self.m.mem_write(query,f[108:120]+f[:36]+f[120:132]);self.write(query+64,'<QQ',holes,struct.unpack_from('<I',f,220)[0]);self.m.mem_write(query+80,f[196:197]);entry=0x14413cd70
  else:
   self.m.mem_write(query,f[108:120]+f[132:144]+f[156:180]);self.write(query+48,'<Q',props)
   self.m.mem_write(query+56,f[120:132]+f[144:156]+f[180:196]);self.m.mem_write(query+96,f[196:197]);entry=0x14413d810
  self.map(0x14808da54,struct.pack('<I',1));self.map(0x148039ea0,bytes(4));self.m.mem_write(self.sp,bytes(0x100));self.write(self.sp,'<Q',self.stop)
  for reg,v in ((x.UC_X86_REG_RCX,query),(x.UC_X86_REG_RDX,result),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(reg,v)
  self.m.emu_start(entry,self.stop,count=100000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Gate original instruction budget')
  if bytes(self.m.mem_read(result-16,16))!=b'\xa5'*16 or bytes(self.m.mem_read(result+16,16))!=b'\xa5'*16:raise ValueError('Gate result canary')
  return bytes(self.m.mem_read(result,16))+struct.pack('<I',0 if self.m.reg_read(x.UC_X86_REG_RAX)&255 else 1)
