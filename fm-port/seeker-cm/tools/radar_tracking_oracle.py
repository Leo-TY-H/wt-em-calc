"""Current complete radar measurement/coast/designation numeric functions.

The actual shared angular calls and their AL result execute. AVX/FMA scalar
power runs in private test-process pages, never a running game process.
"""
import ctypes,hashlib,struct
import capstone as cs
from unicorn import x86_const as x
from designation_oracle import DesignationOracle
from native_power_windows import NativePower
RANGES={0x144157ee0:0x1441584cb,0x1441584d0:0x1441585de,0x1441552d0:0x1441553fd,0x144155400:0x1441557d0,0x146c70a4c:0x146c70c8d}
class RadarTrackingOracle(DesignationOracle):
 def __init__(self,repo,binary):
  self.radar_dispatch=0;super().__init__(repo,binary);self.radar_math=None
  md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a,e in RANGES.items():
   if self.pe.function(a)!=(a,e):raise ValueError('Radar function boundary changed')
   data=self.pe.read(a,e-a);self.map(a,data);self.hashes[hex(a)]=hashlib.sha256(data).hexdigest()
   for ins in md.disasm(data,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      at=ins.address+ins.size+op.mem.disp;n=max(16,op.size);self.map(at,self.pe.read(at,n) if self.pe.offset(at) is not None else bytes(n))
 def guard(self,m,address,size,_):
  if any(a<=address<e for a,e in RANGES.items()):return
  return super().guard(m,address,size,_)
 def power_dispatch(self,m,address,size,_):
  if not self.radar_dispatch:return
  base,exponent=[struct.unpack('<f',struct.pack('<I',m.reg_read(r)&0xffffffff))[0] for r in (x.UC_X86_REG_XMM0,x.UC_X86_REG_XMM1)]
  # Finite ordinary-return test domain covering every current filter coefficient
  # at all capped intervals. These are harness bounds, not game mechanics.
  if not (0<=exponent<=100 and 0<=base<=1 and (base==0 or base>=.75 or exponent<=10 and base>=.1)):raise ValueError('Radar native power harness domain')
  if self.radar_math is None:self.radar_math=NativePower(self.pe)
  math=self.radar_math;ctypes.c_uint.from_address(0x147b672f8).value=1;old=math.getcsr();math.setcsr(0x1f80)
  try:value=math.fn(base,exponent)
  finally:math.setcsr(old)
  m.reg_write(x.UC_X86_REG_XMM0,struct.unpack('<I',struct.pack('<f',value))[0]);sp=m.reg_read(x.UC_X86_REG_RSP);m.reg_write(x.UC_X86_REG_RIP,struct.unpack('<Q',m.mem_read(sp,8))[0]);m.reg_write(x.UC_X86_REG_RSP,sp+8)
 def evaluate_radar(self,f):
  if len(f)!=384:raise ValueError('Radar tracking wire size')
  word=lambda n:struct.unpack_from('<I',f,n)[0];self.radar_dispatch=word(288)
  props,state,quaternion,measurement,result,frame,designation=(self.base+n for n in (0x1000,0x8000,0x9000,0xa000,0xb000,0xc000,0xd000))
  self.m.mem_write(props,bytes(0x408));self.m.mem_write(props+0x3dc,f[:36])
  for mode in range(2):
   for i,(present,base,coeff) in enumerate(((0x168,0x16c,0x3a8),(0x18c,0x190,0x3bc))):
    start=36+i*44;off=mode*0x1c0;self.write(props+off+present,'<B',f[start]);self.m.mem_write(props+off+base,f[start+4:start+8]);self.m.mem_write(props+off+base+8,f[start+8:start+12]);self.m.mem_write(props+off+base+16,f[start+12:start+16]);self.m.mem_write(props+off+base+4,f[start+36:start+40]);self.m.mem_write(props+off+base+12,f[start+40:start+44]);self.m.mem_write(props+coeff,f[start+16:start+36])
  self.m.mem_write(props+0x1c0,f[292:296]);self.write(props+0x3d8,'<B',word(296)&255)
  self.m.mem_write(state-16,b'\xa5'*128);self.m.mem_write(state,f[124:212]);self.write(state+0x58,'<Q',props)
  self.m.mem_write(quaternion,f[212:228]);self.m.mem_write(measurement,f[228:240]);self.m.mem_write(result,f[268:288]);self.m.mem_write(frame,f[300:312]+f[212:228]+f[312:328]);self.m.mem_write(designation,f[328:376])
  self.map(0x147b24695,bytes([word(260)&255]));self.map(0x147b2466d,bytes([word(264)&255]));self.map(0x147b672f8,bytes(4))
  self.m.mem_write(self.sp,bytes(0x100));self.write(self.sp,'<Q',self.stop);kind=word(256)
  if kind==0:
   entry=0x144157ee0;args=((x.UC_X86_REG_RCX,state),(x.UC_X86_REG_RDX,quaternion),(x.UC_X86_REG_R8,measurement),(x.UC_X86_REG_XMM3,word(252)))
   self.m.mem_write(self.sp+0x28,f[240:244]);self.m.mem_write(self.sp+0x30,f[244:248]);self.m.mem_write(self.sp+0x38,f[248:252]);self.write(self.sp+0x40,'<QQ',result,result+8)
  elif kind==1:
   entry=0x1441584d0;args=((x.UC_X86_REG_RCX,state),(x.UC_X86_REG_RDX,quaternion),(x.UC_X86_REG_XMM2,word(248)),(x.UC_X86_REG_R9,result));self.write(self.sp+0x28,'<Q',result+8)
  elif kind in (2,3):entry=0x1441552d0 if kind==2 else 0x144155400;args=((x.UC_X86_REG_RCX,state),(x.UC_X86_REG_RDX,frame),(x.UC_X86_REG_R8,designation),(x.UC_X86_REG_XMM3,word(248)))
  elif kind==4:entry=0x146c70a4c;args=((x.UC_X86_REG_XMM0,word(240)),(x.UC_X86_REG_XMM1,word(244)))
  else:raise ValueError('Radar operation')
  for reg,v in (*args,(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(reg,v)
  self.m.emu_start(entry,self.stop,count=200000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Radar original instruction budget')
  if bytes(self.m.mem_read(state-16,16))!=b'\xa5'*16 or bytes(self.m.mem_read(state+0x60,16))!=b'\xa5'*16:raise ValueError('Radar state canary')
  accepted=bool(self.m.reg_read(x.UC_X86_REG_RAX)&255) if kind in (0,3) else True
  remainder=self.m.reg_read(x.UC_X86_REG_XMM0)&0xffffffff if kind==4 else 0
  return bytes(self.m.mem_read(state,88))+bytes(self.m.mem_read(result,20))+struct.pack('<2I',0 if accepted else 1,remainder)
