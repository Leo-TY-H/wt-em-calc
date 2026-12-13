import hashlib,struct
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from observation_oracle import ObservationOracle
RANGES={0x146c2f9a0:0x146c2fc47,0x146c495f0:0x146c49697}
class SunOracle(ObservationOracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary);self.exp_services={0x146c2d5d4,0x146c2e810};self.native_math=None;self.fused=False;self.exp_reports=0;md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a,e in RANGES.items():
   code=self.pe.read(a,e-a);self.map(a,code);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest()
   for ins in md.disasm(code,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      at=ins.address+ins.size+op.mem.disp;n=max(op.size,16);self.map(at,self.pe.read(at,n) if self.pe.offset(at) is not None else bytes(n))
  for a in self.exp_services|{0x1413d97b0}:self.map(a,b'\xc3')
  self.m.hook_add(uc.UC_HOOK_CODE,self.prefix,begin=0x14414c6a0,end=0x14414c6a0)
 def guard(self,m,address,size,_):
  if address==0x1413d97b0 or address in self.exp_services or any(a<=address<e for a,e in RANGES.items()):return
  return super().guard(m,address,size,_)
 def return_service(self):
  sp=self.m.reg_read(x.UC_X86_REG_RSP);self.m.reg_write(x.UC_X86_REG_RIP,self.ptr(sp));self.m.reg_write(x.UC_X86_REG_RSP,sp+8)
 def prefix(self,m,address,size,_):
  sp=m.reg_read(x.UC_X86_REG_RSP);self.prefixes+=1;self.sun=bytes(m.mem_read(sp+0x1f0,12))+struct.pack('<I',m.reg_read(x.UC_X86_REG_XMM6)&0xffffffff)+self.solar_fixture[1136:1140]
 def service(self,m,address,size,_):
  if address==0x146c2f9a0 and self.fused:
   value=struct.unpack('<f',struct.pack('<I',m.reg_read(x.UC_X86_REG_XMM0)&0xffffffff))[0]
   if -9600.<=float(value)*92.33248261689366<8192.:
    from native_power_windows import NativePower
    if self.native_math is None:self.native_math=NativePower(self.pe)
    result=self.native_math.exp(value);m.reg_write(x.UC_X86_REG_XMM0,struct.unpack('<I',struct.pack('<f',result))[0]);self.return_service();return
  if address in self.exp_services:
   self.exp_reports+=1;self.return_service();return
  if address==0x1413d97b0:
   f=self.solar_fixture;sp=m.reg_read(x.UC_X86_REG_RSP);direction=m.reg_read(x.UC_X86_REG_RDX);distance=self.ptr(sp+0x38);identity=self.ptr(sp+0x40);self.rays+=1
   if self.ptr(sp+0x28) or m.reg_read(x.UC_X86_REG_XMM3)&0xffffffff:raise ValueError('Sun ray fixed arguments')
   self.ray_trace=bytes(m.mem_read(m.reg_read(x.UC_X86_REG_RCX),12))+bytes(m.mem_read(direction,12))+struct.pack('<I',m.reg_read(x.UC_X86_REG_XMM2)&0xffffffff)+bytes(m.mem_read(sp+0x30,4))+bytes(m.mem_read(distance,4))+bytes(m.mem_read(identity,4))
   if struct.unpack_from('<I',f,1152)[0]:m.mem_write(direction,f[1156:1168])
   m.mem_write(distance,f[1176:1180]);self.write(identity,'<I',17);m.reg_write(x.UC_X86_REG_RAX,struct.unpack_from('<I',f,1148)[0]);self.return_service();return
  return super().service(m,address,size,_)
 def evaluate_sun(self,f):
  self.solar_fixture=f;self.rays=0;self.prefixes=0;self.ray_trace=b'\xa5'*40;self.sun=b'\xa5'*20;self.fused=bool(struct.unpack_from('<I',f,1172)[0]);weather=self.base+0x14000
  self.m.mem_write(weather,bytes(0x400));self.m.mem_write(weather+0x310,f[1124:1136]);self.m.mem_write(weather+0x364,f[1120:1121]);self.map(0x147bcced0,struct.pack('<Q',weather if struct.unpack_from('<I',f,1116)[0] else 0))
  for a,off in ((0x14805f0e4,1136),(0x14805f0c8,1140),(0x147b2982c,1144),(0x14805f068,1168)):self.map(a,f[off:off+4])
  result=super().evaluate_observation(f[:1116]);return result+self.sun+struct.pack('<I',self.rays)+self.ray_trace+struct.pack('<I',self.prefixes)
