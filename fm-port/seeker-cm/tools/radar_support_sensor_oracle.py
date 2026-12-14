"""Original sensor maximum leaves and proven zero-emission source branches."""
import hashlib,struct
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from radar_frame_oracle import RadarFrameOracle
RANGES={0x1436aaa80:0x1436aab38,0x1436ab0c0:0x1436ad120,0x14405ad60:0x14405ada7,0x14405adb0:0x14405b544,0x143705200:0x14370523e,0x1404994c0:0x1404994c4}
GETTER=0x22001ef00
class RadarSensorOracle(RadarFrameOracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary);md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a,e in RANGES.items():
   data=self.pe.read(a,e-a);self.map(a,data);self.hashes[hex(a)]=hashlib.sha256(data).hexdigest()
   for ins in md.disasm(data,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      at=ins.address+ins.size+op.mem.disp;n=max(16,op.size);self.map(at,self.pe.read(at,n) if self.pe.offset(at) is not None else bytes(n))
  # evaluate() places its property, row, context and result pages at base+0x20000..0x2a000,
  # above the 0x20000 bytes the base oracle maps.
  self.map(self.base+0x20000,bytes(0x10000))
  self.map(GETTER,b'\xc3');self.m.hook_add(uc.UC_HOOK_CODE,self.getter,begin=GETTER,end=GETTER)
 def guard(self,m,a,size,_):
  if a==GETTER or any(lo<=a<hi for lo,hi in RANGES.items()):return
  return super().guard(m,a,size,_)
 def getter(self,m,a,size,_):
  sp=m.reg_read(x.UC_X86_REG_RSP);m.reg_write(x.UC_X86_REG_RAX,self.base+0x28000);m.reg_write(x.UC_X86_REG_RIP,struct.unpack('<Q',m.mem_read(sp,8))[0]);m.reg_write(x.UC_X86_REG_RSP,sp+8)
 def evaluate(self,f):
  if len(f)!=144:raise ValueError('Sensor wire')
  u=lambda at:struct.unpack_from('<I',f,at)[0];kind,operation,family,mask=[u(j) for j in (0,4,8,12)];obj,props,rows,illum,context,result,incoming=[self.base+j for j in (0x10000,0x20000,0x22000,0x23000,0x25000,0x26000,0x27000)]
  self.m.mem_write(obj,bytes(0x9000));self.m.mem_write(props,bytes(0x500));self.write(obj+0x38,'<Q',props);self.write(props+8,'<Q',rows);self.write(props+0x50,'<Q',illum)
  self.write(props+0x38,'<Q',self.base+0x24000);self.m.mem_write(self.base+0x24000,bytes(0x9c))
  self.m.mem_write(rows,bytes(0x150));self.m.mem_write(illum,bytes(0xb8));self.m.mem_write(rows+0x124,f[40:48]);self.m.mem_write(rows+0x34,f[48:56])
  for j,at in enumerate((56,72)):self.m.mem_write(illum+j*0x5c+0x50,f[at:at+8]);self.m.mem_write(illum+j*0x5c+0x34,f[at+8:at+16])
  self.m.mem_write(obj+0x85a8,f[16:17]);self.m.mem_write(obj+0x85ac,f[20:40]);self.m.mem_write(obj+0x34,f[88:89]);self.m.mem_write(obj+0x64,f[92:93]);self.m.mem_write(obj+0x68,f[96:100])
  if kind==4:self.m.mem_write(props+0x10,f[100:104]);self.m.mem_write(props+0x4b8,f[104:108])
  self.map(0x14805f118,f[108:112]);self.map(0x14805f11c,f[112:116]);self.m.mem_write(incoming,f[116:128]);self.m.mem_write(context,f[128:132]+bytes(28));self.write(context+8,'<Q',context+16);self.write(context+16,'<Q',context+24);self.write(context+24,'<Q',self.base+0x29000);self.write(self.base+0x29040,'<Q',GETTER)
  #The current maximum ignores scale; explicit native callers still receive it.
  def run(entry,signature):
   self.m.mem_write(self.sp,bytes(0x100));self.write(self.sp,'<Q',self.stop)
   if signature:self.write(self.sp+0x28,'<I',mask);self.write(self.sp+0x30,'<Q',incoming)
   values=((x.UC_X86_REG_RCX,obj),(x.UC_X86_REG_RDX,result if signature else family),(x.UC_X86_REG_R8,context if signature else mask),(x.UC_X86_REG_R9,family if signature else 0),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80))
   for reg,v in values:self.m.reg_write(reg,v)
   self.m.emu_start(entry,self.stop,count=10000)
   if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Sensor instruction ceiling')
  self.m.mem_write(result-16,b'\xa5'*92);run(0x1436aaa80 if kind==0 else 0x14405ad60 if kind==4 else 0x1404994c0,False);scalar=struct.pack('<I',self.m.reg_read(x.UC_X86_REG_XMM0)&0xffffffff)
  if operation==0:run(0x1436ab0c0 if kind==0 else 0x14405adb0 if kind==4 else 0x143705200,True);record=bytes(self.m.mem_read(result,60))
  else:record=bytes(60)
  if bytes(self.m.mem_read(result-16,16))!=b'\xa5'*16 or bytes(self.m.mem_read(result+60,16))!=b'\xa5'*16:raise ValueError('Sensor output canary')
  return scalar+record+bytes(4)
