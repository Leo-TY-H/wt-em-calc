"""Run the current optical property loader over explicit decoded DataBlock inputs.

The original loader, designation enum/mask logic, strcmp and scalar math execute.
Decoded key access, allocation and formatting are supplied services. Raw BLK
parsing, wrong-type conversion and shared-name-table layouts are not certified.
"""
import hashlib,struct
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from native_oracle import Oracle
from native_power_windows import NativePower
RANGES={0x14414ac50:0x14414b784,0x1434f0520:0x1434f0668,0x1434ee600:0x1434ee713,0x1434ee720:0x1434ee85d,0x146bf1690:0x146bf16f7}
SERVICES={0x1430a7010,0x1430a5b00,0x1430a75e0,0x1430a5290,0x1430a7ba0,0x1430a9b20,0x1430a5100,0x14021b670,0x1400ed210,0x1431d6bb0,0x1431d77e0,0x14021d1b0,0x22001f200,0x146c6fc60,0x146c70360,0x146c2f5a0}
class OpticalLoaderOracle(Oracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary);self.hashes={};self.map(self.base+0x20000,bytes(0x60000));self.math=NativePower(self.pe)
  md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a,e in RANGES.items():
   code=self.pe.read(a,e-a);self.map(a,code);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest()
   for ins in md.disasm(code,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      addr=ins.address+ins.size+op.mem.disp;self.map(addr,self.pe.read(addr,256) if self.pe.offset(addr) is not None else bytes(256))
  for a in SERVICES:self.map(a,b'\xc3');self.m.hook_add(uc.UC_HOOK_CODE,self.service,begin=a,end=a)
  self.map(0x148036118,struct.pack('<Q',self.base+0x21000));self.write(self.base+0x21000,'<Q',self.base+0x21100);self.write(self.base+0x21140,'<Q',0x22001f200)
 def guard(self,m,address,size,_):
  if address in SERVICES or any(a<=address<e for a,e in RANGES.items()):return
  return super().guard(m,address,size,_)
 def alloc(self,n):
  address=self.cursor;self.cursor+=(n+15)&~15
  if self.cursor>self.base+0x80000:raise ValueError('Bounded loader arena exhausted')
  self.m.mem_write(address,bytes(n));return address
 def string(self,p):
  if not p:return ''
  out=bytearray()
  for i in range(512):
   b=self.m.mem_read(p+i,1)[0]
   if not b:return out.decode('ascii')
   out.append(b)
  raise ValueError('Unterminated loader string')
 def text(self,value):
  value=value.encode('ascii')+b'\0';p=self.alloc(len(value)+8);self.m.mem_write(p,value);return p
 def first(self,name,default):
  value=self.config.get(name,default)
  if isinstance(value,list):return value[0] if value else default
  return value
 def service(self,m,address,size,_):
  sp=m.reg_read(x.UC_X86_REG_RSP);rcx=m.reg_read(x.UC_X86_REG_RCX);rdx=m.reg_read(x.UC_X86_REG_RDX);r8=m.reg_read(x.UC_X86_REG_R8);r9=m.reg_read(x.UC_X86_REG_R9);answer=0
  if address in (0x146c6fc60,0x146c70360,0x146c2f5a0):
   name={0x146c6fc60:'sin',0x146c70360:'cos',0x146c2f5a0:'log'}[address];v=struct.unpack('<f',struct.pack('<I',m.reg_read(x.UC_X86_REG_XMM0)&0xffffffff))[0];value=self.math.scalar(name,v,self.dispatch);m.reg_write(x.UC_X86_REG_XMM0,struct.unpack('<I',struct.pack('<f',value))[0])
  elif address in (0x1430a7010,0x1430a5b00,0x1430a75e0,0x1430a5290):
   name=self.string(rdx);fmt={0x1430a7010:'<f',0x1430a5b00:'<i',0x1430a75e0:'<B',0x1430a5290:'<Q'}[address];default=struct.unpack(fmt,m.mem_read(r8,struct.calcsize(fmt)))[0]
   if address==0x1430a5290:
    value=self.first(name,None);answer=default if value is None else self.text(value)
   else:
    value=self.first(name,default)
    if address==0x1430a7010:m.reg_write(x.UC_X86_REG_XMM0,struct.unpack('<I',struct.pack('<f',value))[0])
    else:answer=int(value)&0xffffffff
   self.reads.append(name)
  elif address==0x1430a7ba0:
   name=self.string(r8);value=self.config.get(name,struct.unpack('<2f',m.mem_read(r9,8)))
   if len(value)!=2:raise ValueError('Expected native Point2')
   self.write(rdx,'<2f',*value);answer=rdx;self.reads.append(name)
  elif address in (0x1430a9b20,0x1400ed210):answer=self.names.get(self.string(rdx),0xffffffff)
  elif address==0x14021b670:answer=0 # Name hashing belongs to the supplied name-table service.
  elif address==0x1430a5100:
   if rdx>=len(self.parameters):raise ValueError('Parameter index')
   value=self.parameters[rdx][1]
   if not isinstance(value,str):raise ValueError('String conversion is outside decoded-service contract')
   answer=self.text(value)
  elif address in (0x1431d6bb0,0x1431d77e0):
   fmt=self.string(rcx if address==0x1431d6bb0 else r8);args=rdx if address==0x1431d6bb0 else r9
   kind=struct.unpack('<I',m.mem_read(args,4))[0];value=struct.unpack('<Q',m.mem_read(args+8,8))[0]
   if kind!=3 or fmt!='rangeBand%i':raise ValueError('Unexpected formatted key')
   value=(fmt%value).encode();answer=len(value)
   if address==0x1431d77e0:m.mem_write(rcx,value+b'\0')
  elif address==0x14021d1b0:self.write(rcx,'<Q',self.alloc(rdx));self.write(rcx+0x14,'<I',rdx)
  elif address!=0x22001f200:raise ValueError('Unrecognized loader service')
  m.reg_write(x.UC_X86_REG_RAX,answer);m.reg_write(x.UC_X86_REG_RIP,struct.unpack('<Q',m.mem_read(sp,8))[0]);m.reg_write(x.UC_X86_REG_RSP,sp+8)
 def load(self,config,sun_mask,sun_brightness,reset_time,dispatch):
  self.config=config;self.dispatch=dispatch;self.cursor=self.base+0x24000;self.names={};self.parameters=[];self.reads=[]
  for name,value in config.items():
   if name not in self.names:self.names[name]=len(self.names)+1
   values=value if isinstance(value,list) and name!='arretAngles' else [value]
   self.parameters.extend((name,v) for v in values)
  block,shared,descriptor=(self.alloc(n) for n in (32,128,16));records=bytearray();extra=bytearray()
  for i,(name,value) in enumerate(self.parameters):
   # Only repeated bandToReject integers and designation strings are consumed
   # through this raw record layout. Other properties use typed key services.
   if isinstance(value,bool):kind=9;payload=int(value)
   elif type(value)is int:kind=2;payload=value&0xffffffff
   elif isinstance(value,str):kind=1;payload=0
   elif isinstance(value,list):
    if name!='arretAngles' or len(value)!=2:raise ValueError('Unsupported raw optical vector')
    kind=4;payload=len(extra);extra.extend(struct.pack('<2f',*value))
   else:kind=3;payload=struct.unpack('<I',struct.pack('<f',value))[0]
   records.extend(struct.pack('<II',(kind<<24)|self.names[name],payload))
  data=records+extra;array=self.alloc(max(8,len(data)));self.m.mem_write(array,bytes(data) if data else bytes(8))
  self.write(block,'<Q',shared);self.write(block+0xc,'<HHii',len(self.parameters),0,-1,-1);self.write(block+0x18,'<Q',descriptor);self.write(shared+0x20,'<I',len(self.names));self.write(descriptor,'<QI',array,len(data))
  props=self.base+0x1000;self.m.mem_write(props,bytes(184));self.map(0x14805f0e4,struct.pack('<I',sun_mask));self.map(0x14805f0c8,struct.pack('<f',sun_brightness));self.map(0x147b24698,struct.pack('<f',reset_time))
  self.m.mem_write(self.sp,bytes(0x100));self.write(self.sp,'<Q',self.stop)
  for reg,v in ((x.UC_X86_REG_RCX,props),(x.UC_X86_REG_RDX,block),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(reg,v)
  self.m.emu_start(0x14414ac50,self.stop,count=200000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Loader instruction budget')
  return bytes(self.m.mem_read(props,184))
