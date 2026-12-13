"""Complete current aircraft unit wrapper with original observation/core/engine.

Bounds and three auxiliary source records are supplied; simple current Gun
signature methods execute original code. Trace compares callback order/arguments.
"""
import hashlib,struct
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from aircraft_oracle import AircraftOracle
RANGES={0x140e5ce70:0x140e5dd5a,0x140e5c900:0x140e5cddc,0x1413ef8f0:0x1413ef8ff,0x1413ef930:0x1413ef95c}
EVENTS={0x140e5c900:1,0x22001f310:2,0x14411c5e0:3,0x1413ef8f0:4,0x1413ef930:5,0x1430fd120:6,0x1430f8260:7,0x140e5dd60:8}
class AircraftSourceOracle(AircraftOracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary);self.map(self.base+0x90000,bytes(0x30000));self.active=False;self.zero_power_calls=0
  md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a,e in RANGES.items():
   data=self.pe.read(a,e-a);self.map(a,data);self.hashes[hex(a)]=hashlib.sha256(data).hexdigest()
   for ins in md.disasm(data,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      addr=ins.address+ins.size+op.mem.disp;n=max(16,op.size);self.map(addr,self.pe.read(addr,n) if self.pe.offset(addr) is not None else bytes(n))
  for a in EVENTS:
   if a in (0x22001f310,0x1430fd120,0x1430f8260,0x140e5dd60):self.map(a,b'\xc3')
   self.m.hook_add(uc.UC_HOOK_CODE,self.event,begin=a,end=a)
 def guard(self,m,a,size,_):
  if a in EVENTS or any(lo<=a<hi for lo,hi in RANGES.items()):return
  return super().guard(m,a,size,_)
 def power_dispatch(self,m,a,size,_):
  base=struct.unpack('<f',struct.pack('<I',m.reg_read(x.UC_X86_REG_XMM0)&0xffffffff))[0];exponent=struct.unpack('<f',struct.pack('<I',m.reg_read(x.UC_X86_REG_XMM1)&0xffffffff))[0]
  if base==0. and exponent>0.:
   # Execute the actual ordinary zero branch, including its selected scalar
   # dispatch, inside Unicorn. Do not bypass the isolated host-math guard.
   self.map(0x147b672f8,struct.pack('<I',self.cpu_dispatch));self.zero_power_calls+=1;return
  self.map(0x147b672f8,bytes(4));return super().power_dispatch(m,a,size,_)
 def trace(self,data):
  for byte in data:self.trace_hash=((self.trace_hash^byte)*1099511628211)&0xffffffffffffffff
 def event(self,m,a,size,_):
  if not self.active:return
  code=EVENTS[a];self.calls+=1;self.trace(struct.pack('<I',code));sp=m.reg_read(x.UC_X86_REG_RSP)
  if code==1:self.trace(struct.pack('<I',m.reg_read(x.UC_X86_REG_RDX)&0xffffffff))
  elif code==2:
   self.trace(struct.pack('<I',m.reg_read(x.UC_X86_REG_R8)&0xffffffff));m.mem_write(m.reg_read(x.UC_X86_REG_RDX),self.fixture[944:968])
  elif code==3:
   aspect=m.reg_read(x.UC_X86_REG_R9);origin=struct.unpack('<Q',m.mem_read(sp+0x48,8))[0];observed=struct.unpack('<Q',m.mem_read(sp+0x28,8))[0]
   self.trace(bytes(m.mem_read(aspect,48)));self.trace(bytes(m.mem_read(origin,12)));count=struct.unpack_from('<I',self.fixture,180)[0];self.trace(struct.pack('<I',count))
   for j in range(count):self.trace(bytes(m.mem_read(observed+j*4,4)));self.trace(struct.pack('<I',m.mem_read(observed+64+j,1)[0]))
  elif code in (4,5):
   index=(m.reg_read(x.UC_X86_REG_RCX)-(self.base+0xb0000))//0x2000;self.trace(struct.pack('<I',index))
   if code==5:
    for r in (x.UC_X86_REG_XMM1,x.UC_X86_REG_XMM2):self.trace(struct.pack('<I',m.reg_read(r)&0xffffffff))
  else:m.mem_write(m.reg_read(x.UC_X86_REG_RDX),self.fixture[1168+(code-6)*60:1228+(code-6)*60])
  if code==2 or code>=6:
   m.reg_write(x.UC_X86_REG_RAX,m.reg_read(x.UC_X86_REG_RDX));m.reg_write(x.UC_X86_REG_RIP,struct.unpack('<Q',m.mem_read(sp,8))[0]);m.reg_write(x.UC_X86_REG_RSP,sp+8)
 def evaluate_source(self,f):
  self.active=False;self.fixture=f;self.trace_hash=14695981039346656037;self.calls=0;word=lambda n:struct.unpack_from('<I',f,n)[0]
  # Reuse the already-audited original core fixture setup. Its output is not
  # supplied to the wrapper: the wrapper executes the core again itself.
  super().evaluate_aircraft(f[:880]);self.m.mem_write(self.base+0x2e000,f[:880])
  unit,props,holder,array,context,vt,out=(self.base+n for n in (0x90000,0xa0000,0xa2000,0xa3000,0xa4000,0xa5000,0xa6000));fm=self.base+0x23000;query=self.base+0x2e000
  self.m.mem_write(self.base+0x90000,bytes(0x30000));self.write(unit+0x3228,'<Q',fm);self.write(unit+0x4950,'<Q',props);self.m.mem_write(props+0x550,f[36:84]);self.m.mem_write(unit+0x228,f[12:36]);self.m.mem_write(unit+0x5b38,f[880:884]);self.m.mem_write(unit+0x1be0,f[884:888]);self.m.mem_write(unit+0x1690,f[888:892]);self.m.mem_write(unit+0x88,f[892:896]);self.m.mem_write(unit+0x90,f[896:900]);self.m.mem_write(unit+0xf90,f[900:902]);self.m.mem_write(unit+0x8c,f[902:904]);self.m.mem_write(unit+0x1be8,f[904:905])
  self.write(unit+0x1660,'<Q',vt);self.write(vt+0x50,'<Q',0x22001f310);self.write(unit+0x10c0,'<Q',holder if f[906] else 0);self.write(holder+0x308,'<Q',array);self.write(holder+0x318,'<I',word(912));self.m.mem_write(fm+0x7da7,f[905:906]);self.m.mem_write(fm+0x2b64,f[908:912]);self.m.mem_write(fm+0x4fa0,f[916:920])
  self.map(0x14805f070,f[920:924]);self.map(0x14805f074,f[924:928]);self.map(0x14805f0cc,f[928:932])
  for j in range(3):self.map(0x14805f150+j*4,f[932+j*4:936+j*4])
  for j in range(16):self.m.mem_write(fm+0x53e4+j*12,f[1040+j*4:1044+j*4]);self.m.mem_write(fm+0x5148+j*28,f[1104+j*4:1108+j*4])
  for j in range(word(180)):
   engine=self.base+0x68000+j*0x4000;a=328+j*136;self.m.mem_write(engine+0x28,f[a+32:a+36]);self.write(engine+0xbc,'<B',word(a+36)&255)
  weapon_vt=self.base+0xa7000;self.write(weapon_vt+0x158,'<Q',0x1413ef8f0);self.write(weapon_vt+0x258,'<Q',0x1413ef930)
  for j in range(word(912)):
   gun=self.base+0xb0000+j*0x2000;gp=gun+0x1000;self.write(array+j*8,'<Q',gun if f[976+j*16] else 0);self.write(gun,'<Q',weapon_vt);self.write(gun+0x3d8,'<Q',gp);self.write(gun+0x2c2,'<B',f[978+j*16]);self.write(gp+0x4c8,'<B',f[977+j*16]);self.m.mem_write(gp+0x4bc,f[980+j*16:984+j*16])
  projected=self.base+0xa8000;self.m.mem_write(projected,f[108:120]+f[972:976])
  self.map(0x147b96d30,bytes(8));self.write(context,'<I',word(968));self.m.mem_write(out,b'\xa5'*60);self.m.mem_write(self.sp,bytes(0x100));self.write(self.sp,'<Q',self.stop)
  for offset,fmt,value in ((0x28,'<I',word(4)),(0x30,'<I',word(8)),(0x38,'<Q',query+84),(0x40,'<Q',projected),(0x48,'<Q',query+120),(0x50,'<I',word(132)),(0x58,'<I',word(136)),(0x60,'<f',0.),(0x68,'<f',1./48.)):self.write(self.sp+offset,fmt,value)
  for reg,value in ((x.UC_X86_REG_RCX,unit),(x.UC_X86_REG_RDX,out),(x.UC_X86_REG_R8,context),(x.UC_X86_REG_R9,word(0)),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(reg,value)
  self.active=True;self.m.emu_start(0x140e5ce70,self.stop,count=200000);self.active=False
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Aircraft wrapper instruction budget')
  return bytes(4)+bytes(self.m.mem_read(out,60))+struct.pack('<QII',self.trace_hash,self.calls,0)+bytes(self.m.mem_read(projected,16))
