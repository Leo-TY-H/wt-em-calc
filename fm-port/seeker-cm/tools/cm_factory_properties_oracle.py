"""Current RocketProps constructors and complete numeric property loader.

Runs original instructions against decoded DataBlocks. Memory allocation, string
operations, diagnostic logging and named render/effect registration are explicit
services. Returned symbolic IDs are relocation records, not native process IDs.
The outer render-resource wrapper is a separate, uncertified boundary.
"""
import hashlib,struct
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from motor_loader_oracle import MotorLoaderOracle

STARTS=(0x14074bb10,0x14140e320,0x14141aa10,0x14140fda0,
        0x143464dc0,0x143464f90,0x1445faaf0,0x141b28fe0,0x146c70e80,0x143667780,0x14143d250)
SERVICES={0x146bebc20:'strlen',0x146c783f0:'memcpy',
 0x146c07c2c:'malloc',0x146c07c8c:'free',0x146c11d04:'strdup',
 0x1400ed4b0:'name_insert',0x14154a9d0:'effect',0x144103ae0:'log',
 0x22001f300:'alloc',0x22001f310:'realloc',0x22001f320:'resize'}
SIZE=0xa80

class CmFactoryPropertiesOracle(MotorLoaderOracle):
 def __init__(self,repo,binary):
  self.extra_ranges=[];super().__init__(repo,binary)
  md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a,e in [self.pe.function(entry) for entry in STARTS]+[(0x140e98740,0x140e988a9)]:
   self.extra_ranges.append((a,e))
   code=self.pe.read(a,e-a);self.map(a,code);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest()
   for ins in md.disasm(code,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      address=ins.address+ins.size+op.mem.disp;n=max(op.size,256)
      self.map(address,self.pe.read(address,n) if self.pe.offset(address) is not None else bytes(n))
  for address in SERVICES:
   self.map(address,b'\xc3');self.m.hook_add(uc.UC_HOOK_CODE,self.service,begin=address,end=address)
  self.m.hook_add(uc.UC_HOOK_MEM_WRITE,self.property_write)
  self.m.hook_add(uc.UC_HOOK_MEM_INVALID,self.invalid_memory)
  self.tracking=False
 def invalid_memory(self,m,access,address,size,value,_):
  self.last_memory={'address':hex(address),'bytes':size,'access':access};return False
 def guard(self,m,address,size,_):
  if address in SERVICES or any(a<=address<e for a,e in self.extra_ranges):return
  return super().guard(m,address,size,_)
 def power_dispatch(self,m,address,size,_):
  if not self.cpu_dispatch:return
  values=[struct.unpack('<f',struct.pack('<I',m.reg_read(reg)&0xffffffff))[0] for reg in (x.UC_X86_REG_XMM0,x.UC_X86_REG_XMM1)]
  value=self.math.power(*values,dispatch=self.cpu_dispatch)
  m.reg_write(x.UC_X86_REG_XMM0,struct.unpack('<I',struct.pack('<f',value))[0])
  sp=m.reg_read(x.UC_X86_REG_RSP);m.reg_write(x.UC_X86_REG_RIP,struct.unpack('<Q',m.mem_read(sp,8))[0]);m.reg_write(x.UC_X86_REG_RSP,sp+8)
 def property_write(self,m,access,address,size,value,_):
  if not self.tracking:return
  lo=max(address,self.props);hi=min(address+size,self.props+SIZE)
  if lo<hi:self.write_mask[lo-self.props:hi-self.props]=b'\x01'*(hi-lo)
 def alloc(self,n):
  if n<0 or n>32768:raise ValueError('Rocket property allocation request bound')
  pointer=super().alloc(n)
  if hasattr(self,'allocations'):self.allocations[pointer]=n
  if self.cursor>=self.base+0x65000:raise ValueError('Rocket property arena reaches TLS reservation')
  return pointer
 def block(self,config,name=''):
  p=super().block(config,name)
  self.block_parameters[p]=[(k,v) for k,v in config.items() if not isinstance(v,dict)]
  return p
 def service(self,m,address,size,_):
  rcx,rdx,r8,r9=(m.reg_read(r) for r in (x.UC_X86_REG_RCX,x.UC_X86_REG_RDX,x.UC_X86_REG_R8,x.UC_X86_REG_R9))
  if rcx in getattr(self,'blocks',{}):
   self.config=self.blocks[rcx];self.parameters=self.block_parameters.get(rcx,[])
  if address in (0x1431d6bb0,0x1431d77e0):
   fmt=self.string(rcx if address==0x1431d6bb0 else r8);args=rdx if address==0x1431d6bb0 else r9
   if '%s' in fmt or fmt in ('weaponCrossSectionParams%i','weaponCrossSectionParams%d'):
    if fmt.count('%')!=1:raise ValueError('Rocket property unsupported format')
    kind,value=struct.unpack('<I4xQ',m.mem_read(args,16))
    if kind!=(3 if fmt.startswith('weaponCrossSectionParams%') else 1):raise ValueError('Rocket property formatted argument type')
    data=(fmt%(value if kind==3 else self.string(value))).encode('ascii')
    if len(data)>200:raise ValueError('Rocket property format bound')
    if address==0x1431d77e0:m.mem_write(rcx,data+b'\0')
    sp=m.reg_read(x.UC_X86_REG_RSP);m.reg_write(x.UC_X86_REG_RAX,len(data));m.reg_write(x.UC_X86_REG_RIP,struct.unpack('<Q',m.mem_read(sp,8))[0]);m.reg_write(x.UC_X86_REG_RSP,sp+8);return
  if address not in SERVICES:return super().service(m,address,size,_)
  kind=SERVICES[address];answer=0
  if kind=='strlen':answer=len(self.string(rcx).encode('ascii'))
  elif kind=='memcpy':
   if r8>32768:raise ValueError('Rocket property copy bound')
   if r8:m.mem_write(rcx,bytes(m.mem_read(rdx,r8)))
   answer=rcx
  elif kind in ('alloc','malloc'):answer=self.alloc(rdx if kind=='alloc' else rcx)
  elif kind=='realloc':
   answer=self.alloc(r8)
   if rdx:
    n=min(self.allocations[rdx],r8)
    if n:m.mem_write(answer,bytes(m.mem_read(rdx,n)))
  elif kind=='resize':answer=0 # Report inability; original allocator must take its reallocation path.
  elif kind=='strdup':answer=self.text(self.string(rcx))
  elif kind=='name_insert':
   name=self.string(rdx);key=('name',name)
   if key not in self.symbols:self.symbols[key]=len(self.symbols)+1
   answer=self.symbols[key]
  elif kind=='effect':
   name=self.string(rcx);key=('effect',name)
   if key not in self.symbols:self.symbols[key]=len(self.symbols)+1
   answer=self.symbols[key]
  elif kind=='log':self.log_calls+=1
  elif kind!='free':raise ValueError('Unknown Rocket property service')
  sp=m.reg_read(x.UC_X86_REG_RSP);m.reg_write(x.UC_X86_REG_RAX,answer)
  m.reg_write(x.UC_X86_REG_RIP,struct.unpack('<Q',m.mem_read(sp,8))[0]);m.reg_write(x.UC_X86_REG_RSP,sp+8)
 def call(self,entry,block=0,name=0):
  self.m.mem_write(self.sp,bytes(0x100));self.write(self.sp,'<Q',self.stop)
  for reg,value in ((x.UC_X86_REG_RCX,self.props),(x.UC_X86_REG_RDX,block),(x.UC_X86_REG_R8,name),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):
   self.m.reg_write(reg,value)
  try:self.m.emu_start(entry,self.stop,count=500000)
  except Exception as exc:
   raise RuntimeError(str(exc)+' at '+hex(self.m.reg_read(x.UC_X86_REG_RIP))+'; memory='+str(self.last_memory)+'; last_keys='+str(self.reads[-4:])) from exc
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Rocket property instruction ceiling')
 def load_properties(self,config,geometry,name,cookoff_default,sensor_constants,dispatch=0,mode_flags=0,padding=0xa5,mode35=0):
  if len(geometry)!=104:raise ValueError('Current loaded geometry must be104 bytes')
  self.tracking=False;self.cursor=self.base+0x24000;self.names={};self.blocks={};self.block_parameters={};self.parameters=[];self.reads=[];self.dispatch=dispatch;self.cpu_dispatch=dispatch
  self.allocations={};self.symbols={};self.log_calls=0;self.write_mask=bytearray(SIZE);self.last_memory=None
  self.shared=self.alloc(128);block=self.block(config);empty=self.block({});sensors=self.block({k:v for k,v in sensor_constants.items() if k in ('weaponCrossSectionParams0','weaponCrossSectionParams1')})
  self.write(self.shared+0x20,'<I',len(self.names));self.map(0x148038c38,bytes(self.m.mem_read(empty,32)));self.blocks[0x148038c38]={};self.block_parameters[0x148038c38]=[]
  name_pointer=self.text(name)
  # Same registry identity is set by14140eaa0 before virtual loader+8. Identity1
  # is an explicit extraction-local relocation, not a process-native bank ID.
  geometry_pointer=self.base+0x1b000;bank=self.base+0x1c000
  self.m.mem_write(geometry_pointer,geometry);self.write(bank+8,'<Q',geometry_pointer)
  self.map(0x147ba33c0,bytes(0x68));self.write(0x147ba33c0,'<Q',bank);self.write(0x147ba3420,'<I',2)
  for address in (0x148036100,0x148036110,0x148036118):self.map(address,struct.pack('<Q',self.base+0x21000))
  self.write(self.base+0x21000,'<Q',self.base+0x21100)
  for offset,target in ((0x18,0x22001f300),(0x30,0x22001f320),(0x38,0x22001f310),(0x40,0x22001f200)):self.write(self.base+0x21100+offset,'<Q',target)
  self.map(0x147bc8960,struct.pack('<I',mode_flags));self.map(0x147b672f8,bytes(4))
  self.m.mem_write(self.sp,bytes(0x100));self.m.reg_write(x.UC_X86_REG_RSP,self.sp);self.m.reg_write(x.UC_X86_REG_R12,sensors)
  self.m.emu_start(0x140e98740,0x140e988a9,count=10000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=0x140e988a9:raise ValueError('Weapon RCS globals instruction ceiling')
  self.rcs_globals=bytes(self.m.mem_read(0x14805f148,8))
  self.map(0x147bbde80,struct.pack('<Q',self.base+0x1d000));self.write(self.base+0x1d035,'<B',mode35)
  self.map(self.base+0x90000,bytes(0x4000));self.map(0x147bc0780,struct.pack('<Q',self.base+0x90000));self.write(self.base+0x91da0,'<f',cookoff_default)
  self.props=self.base+0x1000;self.m.mem_write(self.props-16,b'\x7e'*16+bytes([padding])*SIZE+b'\x7e'*16)
  self.tracking=True
  try:
   self.call(0x14140e320)
   self.write(self.props+8,'<II',0,1);self.write_mask[8:16]=b'\x01'*8
   self.call(0x14140fda0,block,name_pointer)
  finally:self.tracking=False
  if bytes(self.m.mem_read(self.props-16,16))!=b'\x7e'*16 or bytes(self.m.mem_read(self.props+SIZE,16))!=b'\x7e'*16:raise ValueError('RocketProps allocation canary')
  packet=bytes(self.m.mem_read(self.props,SIZE))
  # Retain only pointed-to allocations referenced directly by the property
  # image. This is bounded and preserves strings/rows without retaining BLKs.
  pointed=[]
  for offset in range(0,SIZE-7,8):
   value=struct.unpack_from('<Q',packet,offset)[0]
   if value in self.allocations:
    n=self.allocations[value]
    pointed.append({'offset':offset,'address':value,'bytes':bytes(self.m.mem_read(value,n)).hex()})
  return packet,bytes(self.write_mask),{'pointers':pointed,'symbols':[{'kind':k[0],'name':k[1],'id':v} for k,v in self.symbols.items()],'log_calls':self.log_calls,'lookup_keys':sorted(set(self.reads))}
