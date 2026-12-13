"""Complete current IR FlightProps constructor/loader with decoded BLK inputs.

Original parent, optical, INS, launch-table and controller loaders execute.
Typed key access and allocation are explicit services; numerical defaults,
sorting, table conditioning and scalar math remain original instructions.
"""
import ctypes,hashlib,math as pymath,re,struct
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from radar_properties_oracle import RadarPropertiesOracle
STARTS=(0x1440293e0,0x144029610,0x145508f40,0x14550a8e0,0x14550bf00,0x14550c860,
        0x14550efc0,0x144160d70,0x1431b6e10,0x14402fb90)
REQUIRED_VECTORS={0x1430adb00:2,0x1430adc30:2,0x1430ae3c0:4,0x1430ae500:4}
EXTRA={0x22001f218,0x22001f230,0x22001f238,0x22001f240,0x140258ed0,
       0x146c783f0,0x146c78a90,0x146c07c8c,0x146c70e80,0x146bf1478,0x144103ae0,*REQUIRED_VECTORS}
def native_controller_scalar(math,value,dispatch):
 if not pymath.isfinite(value):raise ValueError('IR controller scalar nonfinite input requires error-service binding')
 name='scalar_146c70e80';start,end=0x146c70e80,0x146c714f3
 if name not in math.scalar_functions:
  code=math.pe.read(start,end-start);math.scalar_hashes[name]=hashlib.sha256(code).hexdigest();math.map(start,code);md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for ins in md.disasm(code,start):
   for op in ins.operands:
    if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
     a=ins.address+ins.size+op.mem.disp;n=max(op.size,16);math.map(a,math.pe.read(a,n) if math.pe.offset(a) is not None else bytes(n))
  for page in range(start&~65535,((end-1)&~65535)+1,65536):
   old=ctypes.c_ulong()
   if not math.kernel.VirtualProtect(page,65536,0x20,ctypes.byref(old)):raise ctypes.WinError(ctypes.get_last_error())
   math.readonly.add(page)
  math.scalar_functions[name]=ctypes.WINFUNCTYPE(ctypes.c_float,ctypes.c_float)(start);math.scalar_calls[name]=0
 ctypes.c_uint.from_address(0x147b672f8).value=dispatch;old=math.getcsr();math.setcsr(0x1f80)
 try:math.scalar_calls[name]+=1;return math.scalar_functions[name](value)
 finally:math.setcsr(old)
class IrFlightPropertiesOracle(RadarPropertiesOracle):
 def __init__(self,repo,binary):
  self.ir_ranges={};super().__init__(repo,binary);md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a in STARTS:
   bounds=self.pe.function(a)
   if not bounds or bounds[0]!=a:raise ValueError('IR loader boundary changed')
   self.ir_ranges[a]=bounds[1]
  for a,e in self.ir_ranges.items():
   code=self.pe.read(a,e-a);self.map(a,code);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest()
   for ins in md.disasm(code,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      at=ins.address+ins.size+op.mem.disp;self.map(at,self.pe.read(at,256) if self.pe.offset(at) is not None else bytes(256))
  for a in EXTRA:self.map(a,b'\xc3');self.m.hook_add(uc.UC_HOOK_CODE,self.service,begin=a,end=a)
  self.map(0x148036110,struct.pack('<QQ',self.base+0x21000,self.base+0x21000));self.write(self.base+0x21000,'<Q',self.base+0x21100)
  for off,a in ((0x18,0x22001f218),(0x30,0x22001f230),(0x38,0x22001f238),(0x40,0x22001f240)):self.write(self.base+0x21100+off,'<Q',a)
  self.map(0x148038c38,bytes(32));self.write(self.base+0x20058,'<Q',self.base+0x23000);self.m.mem_write(self.base+0x23000,struct.pack('<Q',self.base+0x22000)*512);self.m.reg_write(x.UC_X86_REG_GS_BASE,self.base+0x20000)
  self.write(self.base+0x22004,'<I',0x7fffffff);self.write(self.base+0x22008,'<B',1);self.write(self.base+0x22160,'<Q',self.base+0x21000)
  self.allocations={};self.creating_props=False;self.lookup_sites={};self.block_paths={};self.loader_diagnostics=[]
 def guard(self,m,a,size,_):
  if a in EXTRA or any(lo<=a<hi for lo,hi in self.ir_ranges.items()):return
  return super().guard(m,a,size,_)
 def alloc(self,n):
  if n<0 or n>262144:raise ValueError('IR allocation ceiling')
  address=super().alloc(n)
  if hasattr(self,'allocations'):self.allocations[address]=n
  return address
 def block(self,config,name='',path=()):
  if len(self.blocks)>=128:raise ValueError('IR decoded block ceiling')
  p=self.alloc(32);self.blocks[p]=config;self.block_paths[p]=path;params=[];children=[]
  repeated={'bandToReject','band','designationSourceType','constantDesignationSourceType','afterLaunchDesignationSourceType'}
  for key,value in config.items():
   if key not in self.names:self.names[key]=len(self.names)+1
   if isinstance(value,dict):children.append((key,value))
   elif isinstance(value,list) and value and isinstance(value[0],dict):children.extend((key,v) for v in value)
   elif isinstance(value,list) and (key in repeated or value and isinstance(value[0],(list,str))):params.extend((key,v) for v in value)
   else:params.append((key,value))
  self.block_parameters[p]=params;child_ptrs=[self.block(v,k,path+(k,)) for k,v in children];records=bytearray();extra=bytearray()
  for key,value in params:
   if isinstance(value,bool):kind=9;payload=int(value)
   elif type(value)is int:kind=2;payload=value&0xffffffff
   elif isinstance(value,float):kind=3;payload=struct.unpack('<I',struct.pack('<f',value))[0]
   elif isinstance(value,list) and 2<=len(value)<=4 and all(isinstance(v,(int,float)) for v in value):kind=len(value)+2;payload=len(extra);extra.extend(struct.pack('<'+'f'*len(value),*value))
   elif isinstance(value,str):kind=1;payload=0
   else:raise ValueError('Unsupported IR decoded field '+'.'.join(path+(key,)))
   records.extend(struct.pack('<II',(kind<<24)|self.names[key],payload))
  data=records+extra+b''.join(struct.pack('<Q',v) for v in child_ptrs);desc=self.alloc(16);array=self.alloc(max(8,len(data)));self.m.mem_write(array,bytes(data) if data else bytes(8));self.write(desc,'<QI',array,len(data));self.write(p,'<QIHHiiQ',self.shared,self.names[name]+1 if name else 0,len(params),len(children),-1,-1,desc);return p
 def service(self,m,address,size,_):
  a,b,c,d=[m.reg_read(reg) for reg in (x.UC_X86_REG_RCX,x.UC_X86_REG_RDX,x.UC_X86_REG_R8,x.UC_X86_REG_R9)];sp=m.reg_read(x.UC_X86_REG_RSP);answer=0
  if a in self.blocks:
   self.config=self.blocks[a];self.parameters=self.block_parameters.get(a,[])
   key_pointer=c if address in REQUIRED_VECTORS or address in (0x1430a7ba0,0x1430a8020,0x1430a8480) else b
   if address in REQUIRED_VECTORS or address in (0x1430a7010,0x1430a5b00,0x1430a75e0,0x1430a5290,0x1430a7ba0,0x1430a8020,0x1430a8480,0x1430ad460,0x1430ad330):
    key=self.string(key_pointer);site=struct.unpack('<Q',m.mem_read(sp,8))[0];identity=(site,'.'.join(self.block_paths.get(a,())+(key,)));self.lookup_sites[identity]=self.lookup_sites.get(identity,0)+1
  if address==0x22001f218:
   if self.creating_props:
    if b!=0x480:raise ValueError('IR FlightProps allocation differs')
    answer=self.base+0x1000
   else:answer=self.alloc(b)
  elif address==0x22001f230:answer=0 #Allocation service declines in-place resize; original realloc path follows.
  elif address==0x22001f238:
   answer=self.alloc(c)
   if b:
    if b not in self.allocations:raise ValueError('Unknown IR realloc source')
    m.mem_write(answer,bytes(m.mem_read(b,min(c,self.allocations[b]))))
  elif address in (0x22001f240,0x146c07c8c):pass
  elif address==0x140258ed0:
   if b>4096:raise ValueError('IR curve capacity ceiling')
   old,count=struct.unpack('<QI',m.mem_read(a,12));new=self.alloc(max(12,b*12))
   if count:
    if count>b:raise ValueError('IR curve shrink not expected')
    m.mem_write(new,bytes(m.mem_read(old,count*12)))
   self.write(a,'<Q',new);self.write(a+12,'<I',b)
  elif address==0x146c783f0:
   if c>262144:raise ValueError('IR memcpy ceiling')
   if c:m.mem_write(a,bytes(m.mem_read(b,c)))
   answer=a
  elif address==0x146c78a90:
   if c>262144:raise ValueError('IR memset ceiling')
   if c:m.mem_write(a,bytes([b&255])*c)
   answer=a
  elif address==0x146c70e80:
   value=struct.unpack('<f',struct.pack('<I',m.reg_read(x.UC_X86_REG_XMM0)&0xffffffff))[0];value=native_controller_scalar(self.math,value,self.dispatch);m.reg_write(x.UC_X86_REG_XMM0,struct.unpack('<I',struct.pack('<f',value))[0])
  elif address in REQUIRED_VECTORS:
   n=REQUIRED_VECTORS[address];key=self.string(c);value=self.blocks[a].get(key)
   if not isinstance(value,list) or len(value)!=n:raise ValueError('Required IR vector missing/wrong type '+key)
   self.write(b,'<'+'f'*n,*value);self.reads.append(key);answer=b
  elif address in (0x1431d6bb0,0x1431d77e0):
   fmt=self.string(a if address==0x1431d6bb0 else c);args=b if address==0x1431d6bb0 else d
   if not re.fullmatch(r'[A-Za-z_][A-Za-z_0-9]*%[di]',fmt):return super().service(m,address,size,_)
   kind,value=struct.unpack('<I4xQ',m.mem_read(args,16))
   if kind!=3:raise ValueError('IR formatted-key type')
   text=(fmt%value).encode();answer=len(text)
   if address==0x1431d77e0:m.mem_write(a,text+b'\0')
  elif address==0x144103ae0:
   message=self.string(b);site=struct.unpack('<Q',m.mem_read(sp,8))[0]
   if len(self.loader_diagnostics)<16:self.loader_diagnostics.append({'site':hex(site),'format':message})
   else:raise ValueError('IR loader diagnostic record cap')
  elif address==0x146bf1478:raise ValueError('Unexpected IR TLS allocator initialization')
  else:return super().service(m,address,size,_)
  m.reg_write(x.UC_X86_REG_RAX,answer);m.reg_write(x.UC_X86_REG_RIP,struct.unpack('<Q',m.mem_read(sp,8))[0]);m.reg_write(x.UC_X86_REG_RSP,sp+8)
 def invoke(self,entry,first,second):
  self.m.mem_write(self.sp,bytes(0x100));self.write(self.sp,'<Q',self.stop)
  for reg,value in ((x.UC_X86_REG_RCX,first),(x.UC_X86_REG_RDX,second),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(reg,value)
  self.m.emu_start(entry,self.stop,count=3000000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('IR parent loader instruction budget')
 def load_parent(self,config,globals_,dispatch=0,canonical_base=0x50000000):
  self.cursor=self.base+0x24000;self.allocations={};self.names={};self.blocks={0x148038c38:{}};self.block_paths={0x148038c38:()};self.block_parameters={0x148038c38:[]};self.parameters=[];self.reads=[];self.dispatch=dispatch;self.lookup_sites={};self.loader_diagnostics=[]
  self.shared=self.alloc(128);block=self.block(config);self.write(self.shared+0x20,'<I',len(self.names));self.map(0x147b672f8,bytes(4))
  for address,key,fmt in ((0x14805f0e4,'sun_mask','<I'),(0x14805f0c8,'sun_brightness','<f'),(0x147b24698,'reset_time','<f')):self.map(address,struct.pack(fmt,globals_[key]))
  props=self.base+0x1000;self.m.mem_write(props-16,b'\xa5'*16+bytes(0x480)+b'\xa5'*16);self.creating_props=True
  try:self.invoke(0x1440293e0,self.base+0x21000,0)
  finally:self.creating_props=False
  if self.m.reg_read(x.UC_X86_REG_RAX)!=props:raise ValueError('IR constructor identity')
  self.invoke(0x144029610,props,block)
  if bytes(self.m.mem_read(props-16,16))!=b'\xa5'*16 or bytes(self.m.mem_read(props+0x480,16))!=b'\xa5'*16:raise ValueError('IR parent property canary')
  image=bytearray(self.m.mem_read(props,0x480));regions=[]
  for ordinal,(offset,stride,count_offset,capacity_offset) in enumerate(((0x58,12,8,12),(0x68,108,16,20),(0x260,12,8,12),(0x270,12,8,12),(0x2b0,12,8,12),(0x310,12,8,12))):
   pointer=struct.unpack_from('<Q',image,offset)[0];count=struct.unpack_from('<I',image,offset+count_offset)[0];capacity=struct.unpack_from('<I',image,offset+capacity_offset)[0]
   if count>capacity or count>4096 or (count and not pointer):raise ValueError('IR property vector extent')
   data=bytes(self.m.mem_read(pointer,count*stride)) if count else b'';canonical=canonical_base+0x10000+ordinal*0x10000 if pointer else 0;struct.pack_into('<Q',image,offset,canonical)
   regions.append({'address':canonical,'field_offset':offset,'count':count,'capacity':capacity,'stride':stride,'data':data})
  struct.pack_into('<Q',image,0x70,0x5fff0000) #Explicit opaque allocator identity, never a numerical input.
  return bytes(image),regions
