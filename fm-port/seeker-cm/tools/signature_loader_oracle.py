"""Current projectile signature constructor/loader with decoded BLK services.

The original instructions walk nested dynamic DataBlocks and repeated integer
parameters. Typed key lookup and formatting are explicit supplied services;
this does not certify the raw BLK parser or the later geometry-derived RCS cache.
"""
import hashlib,re,struct
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from optical_loader_oracle import OpticalLoaderOracle

RANGES={0x14387f270:0x14387f543,0x14387f550:0x143881a92}
VECTORS={0x1430a8020:3,0x1430a8480:4}

class SignatureLoaderOracle(OpticalLoaderOracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary)
  md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a,e in RANGES.items():
   code=self.pe.read(a,e-a);self.map(a,code);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest()
   for ins in md.disasm(code,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      addr=ins.address+ins.size+op.mem.disp
      self.map(addr,self.pe.read(addr,256) if self.pe.offset(addr) is not None else bytes(256))
  for a in VECTORS:self.map(a,b'\xc3');self.m.hook_add(uc.UC_HOOK_CODE,self.service,begin=a,end=a)
  # RIP-relative data discovery includes this BSS slot; install the supplied
  # allocator after mapping the loader's original data references.
  self.map(0x148036118,struct.pack('<Q',self.base+0x21000))

 def guard(self,m,address,size,_):
  if address in VECTORS or any(a<=address<e for a,e in RANGES.items()):return
  return super().guard(m,address,size,_)

 def block(self,config,name=''):
  if len(self.blocks)>=128:raise ValueError('Decoded tree exceeds bounded node count')
  p=self.alloc(32);self.blocks[p]=config
  params=[];children=[]
  for key,value in config.items():
   if key not in self.names:self.names[key]=len(self.names)+1
   if isinstance(value,dict):children.append((key,value));continue
   if isinstance(value,list) and value and isinstance(value[0],dict):
    children.extend((key,v) for v in value);continue
   values=value if key=='additionalBand' and isinstance(value,list) else [value]
   params.extend((key,v) for v in values)
  child_ptrs=[self.block(v,k) for k,v in children]
  records=bytearray();extra=bytearray()
  for key,value in params:
   payload=0
   if isinstance(value,bool):kind=9;payload=int(value)
   elif type(value)is int:
    if -(1<<31)<=value<(1<<31):kind=2;payload=value&0xffffffff
    else:kind=12;payload=len(extra);extra.extend(struct.pack('<q',value))
   elif isinstance(value,(float,int)):kind=3;payload=struct.unpack('<I',struct.pack('<f',value))[0]
   elif isinstance(value,list):
    if not re.fullmatch(r'(emissionProfile|profile)\d*',key):raise ValueError('Unknown vector key '+key)
    if len(value) not in (3,4):raise ValueError('Signature profile vector length')
    kind=len(value)+2;payload=len(extra);extra.extend(struct.pack('<'+'f'*len(value),*value))
   else:raise ValueError('Unsupported decoded signature parameter '+key)
   records.extend(struct.pack('<II',(kind<<24)|self.names[key],payload))
  data=records+extra+b''.join(struct.pack('<Q',v) for v in child_ptrs)
  desc=self.alloc(16);array=self.alloc(max(8,len(data)));self.m.mem_write(array,bytes(data) if data else bytes(8))
  self.write(desc,'<QI',array,len(data));self.write(p,'<QIHHiiQ',self.shared,self.names[name]+1 if name else 0,len(params),len(children),-1,-1,desc)
  return p

 def service(self,m,address,size,_):
  rcx=m.reg_read(x.UC_X86_REG_RCX)
  if address in (0x1430a7010,0x1430a5b00,0x1430a75e0,0x1430a5290):
   if rcx not in self.blocks:raise ValueError('Unknown decoded block')
   self.config=self.blocks[rcx]
  if address in VECTORS:
   rdx=m.reg_read(x.UC_X86_REG_RDX);r8=m.reg_read(x.UC_X86_REG_R8);r9=m.reg_read(x.UC_X86_REG_R9)
   n=VECTORS[address];key=self.string(r8);value=self.blocks[rcx].get(key,struct.unpack('<'+'f'*n,m.mem_read(r9,n*4)))
   if len(value)!=n:raise ValueError('Wrong signature vector type '+key)
   self.write(rdx,'<'+'f'*n,*value);self.reads.append(key);answer=rdx
  elif address in (0x1431d6bb0,0x1431d77e0):
   rdx=m.reg_read(x.UC_X86_REG_RDX);r8=m.reg_read(x.UC_X86_REG_R8);r9=m.reg_read(x.UC_X86_REG_R9)
   fmt=self.string(rcx if address==0x1431d6bb0 else r8);args=rdx if address==0x1431d6bb0 else r9
   kind=struct.unpack('<I',m.mem_read(args,4))[0];value=struct.unpack('<Q',m.mem_read(args+8,8))[0]
   if kind!=3 or not re.fullmatch(r'(multiplier|emission|addend|ownEmission|emissionProfile|profile)%[di]',fmt):raise ValueError('Unexpected signature key format '+fmt)
   value=(fmt%value).encode();answer=len(value)
   if address==0x1431d77e0:m.mem_write(rcx,value+b'\0')
  else:return super().service(m,address,size,_)
  sp=m.reg_read(x.UC_X86_REG_RSP);m.reg_write(x.UC_X86_REG_RAX,answer);m.reg_write(x.UC_X86_REG_RIP,struct.unpack('<Q',m.mem_read(sp,8))[0]);m.reg_write(x.UC_X86_REG_RSP,sp+8)

 def load_signature(self,config,padding=0):
  self.cursor=self.base+0x24000;self.names={};self.blocks={};self.parameters=[];self.reads=[]
  self.shared=self.alloc(128);block=self.block(config);self.write(self.shared+0x20,'<I',len(self.names))
  props=self.base+0x1000;self.m.mem_write(props-16,bytes([0xa5])*16+bytes([padding])*844+bytes([0xa5])*16)
  for entry in RANGES:
   self.m.mem_write(self.sp,bytes(0x100));self.write(self.sp,'<Q',self.stop)
   for reg,v in ((x.UC_X86_REG_RCX,props),(x.UC_X86_REG_RDX,block),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(reg,v)
   self.m.emu_start(entry,self.stop,count=300000)
   if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Signature loader instruction budget')
  if bytes(self.m.mem_read(props-16,16))!=b'\xa5'*16 or bytes(self.m.mem_read(props+844,16))!=b'\xa5'*16:raise ValueError('Signature output canary')
  return bytes(self.m.mem_read(props,844))
