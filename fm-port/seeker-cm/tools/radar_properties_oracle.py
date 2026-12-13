"""Original current radar property loaders with decoded DataBlock services.

Fresh 0x408 destination, current band-class inputs and reset-time input are
explicit. All antenna, filter, units and defaults execute original code.
"""
import hashlib,re,struct
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from signature_loader_oracle import SignatureLoaderOracle,VECTORS
STARTS=(0x144154510,0x14413ac20,0x14413a260,0x14413a5c0,0x144139ae0,0x14413b5a0,0x14413d250,
        0x146c731f0,0x146c72f94,0x146c12e8c,0x146c70c90,0x146c495f0)
LEAF_RANGES={0x146c182c4:0x146c1830d,0x146c18428:0x146c184fd}
EXTRA_SERVICES=(0x1430ad460,0x1430ad330,0x146bebc20,0x146c2e810)
class RadarPropertiesOracle(SignatureLoaderOracle):
 def __init__(self,repo,binary):
  self.radar_ranges={};super().__init__(repo,binary);md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a in STARTS:
   bounds=self.pe.function(a)
   if not bounds or bounds[0]!=a:raise ValueError('Radar loader function start changed')
   self.radar_ranges[a]=bounds[1]
  self.radar_ranges.update(LEAF_RANGES)
  for a,e in self.radar_ranges.items():
   code=self.pe.read(a,e-a);self.map(a,code);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest()
   for ins in md.disasm(code,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      at=ins.address+ins.size+op.mem.disp;self.map(at,self.pe.read(at,256) if self.pe.offset(at) is not None else bytes(256))
  for a in EXTRA_SERVICES:self.map(a,b'\xc3');self.m.hook_add(uc.UC_HOOK_CODE,self.service,begin=a,end=a)
  #146c184c0/cd use image-base-relative indexed tables, not RIP-relative loads.
  self.map(0x146c7d408,self.pe.read(0x146c7d408,0x30))
  self.map(0x148036118,struct.pack('<Q',self.base+0x21000));self.map(0x148038c38,bytes(32));self.fp_status_calls=0
 def guard(self,m,a,size,_):
  if a in EXTRA_SERVICES or any(lo<=a<hi for lo,hi in self.radar_ranges.items()):return
  return super().guard(m,a,size,_)
 def block(self,config,name=''):
  if len(self.blocks)>=128:raise ValueError('Radar decoded block limit')
  p=self.alloc(32);self.blocks[p]=config;params=[];children=[]
  for key,value in config.items():
   if key not in self.names:self.names[key]=len(self.names)+1
   if isinstance(value,dict):children.append((key,value))
   elif isinstance(value,list) and value and isinstance(value[0],dict):children.extend((key,v) for v in value)
   elif isinstance(value,list) and (key=='band' or value and isinstance(value[0],(list,str))):params.extend((key,v) for v in value)
   else:params.append((key,value))
  self.block_parameters[p]=params;child_ptrs=[self.block(v,k) for k,v in children];records=bytearray();extra=bytearray()
  for key,value in params:
   if isinstance(value,bool):kind=9;payload=int(value)
   elif type(value)is int:kind=2;payload=value&0xffffffff
   elif isinstance(value,float):kind=3;payload=struct.unpack('<I',struct.pack('<f',value))[0]
   elif isinstance(value,list) and 2<=len(value)<=4 and all(isinstance(v,(int,float)) for v in value):
    kind=len(value)+2;payload=len(extra);extra.extend(struct.pack('<'+'f'*len(value),*value))
   elif isinstance(value,str):kind=1;payload=0 # string getter is an explicit decoded service
   else:raise ValueError('Unsupported radar decoded field '+key)
   records.extend(struct.pack('<II',(kind<<24)|self.names[key],payload))
  data=records+extra+b''.join(struct.pack('<Q',v) for v in child_ptrs);desc=self.alloc(16);array=self.alloc(max(8,len(data)));self.m.mem_write(array,bytes(data) if data else bytes(8));self.write(desc,'<QI',array,len(data));self.write(p,'<QIHHiiQ',self.shared,self.names[name]+1 if name else 0,len(params),len(children),-1,-1,desc);return p
 def service(self,m,address,size,_):
  rcx=m.reg_read(x.UC_X86_REG_RCX);rdx=m.reg_read(x.UC_X86_REG_RDX);r8=m.reg_read(x.UC_X86_REG_R8);r9=m.reg_read(x.UC_X86_REG_R9);answer=0
  if rcx in self.blocks:
   self.config=self.blocks[rcx];self.parameters=self.block_parameters.get(rcx,[])
  if address in VECTORS:
   #1430a85b0..85c3 stops at the FIRST matching parameter, including repeated keys.
   n=VECTORS[address];key=self.string(r8);default=struct.unpack('<'+'f'*n,m.mem_read(r9,n*4));value=next((v for k,v in self.block_parameters[rcx] if k==key),default)
   if not isinstance(value,(list,tuple)) or len(value)!=n or not all(type(v) in (int,float) for v in value):value=default
   self.write(rdx,'<'+'f'*n,*value);self.reads.append(key);answer=rdx
  elif address in (0x1430ad460,0x1430ad330):
   key=self.string(rdx);value=self.blocks[rcx].get(key)
   if not isinstance(value,(float,int)) or isinstance(value,bool):raise ValueError('Missing/wrong-type required radar real '+key)
   m.reg_write(x.UC_X86_REG_XMM0,struct.unpack('<I',struct.pack('<f',value))[0]);self.reads.append(key)
  elif address==0x146bebc20:answer=len(self.string(rcx))
  elif address==0x146c2e810:self.fp_status_calls+=1
  elif address in (0x1431d6bb0,0x1431d77e0):
   fmt=self.string(rcx if address==0x1431d6bb0 else r8);args=rdx if address==0x1431d6bb0 else r9
   if not re.fullmatch(r'range%[di]',fmt):return super().service(m,address,size,_)
   kind,value=struct.unpack('<I4xQ',m.mem_read(args,16))
   if kind!=3:raise ValueError('Radar formatted-key type')
   data=(fmt%value).encode();answer=len(data)
   if address==0x1431d77e0:m.mem_write(rcx,data+b'\0')
  else:return super().service(m,address,size,_)
  sp=m.reg_read(x.UC_X86_REG_RSP);m.reg_write(x.UC_X86_REG_RAX,answer);m.reg_write(x.UC_X86_REG_RIP,struct.unpack('<Q',m.mem_read(sp,8))[0]);m.reg_write(x.UC_X86_REG_RSP,sp+8)
 def load_radar(self,config,globals_,dispatch=0):
  if config.get('name') is not None:raise ValueError('Named radar mode registry requires its explicit resource service')
  self.cursor=self.base+0x24000;self.names={};self.blocks={0x148038c38:{}};self.block_parameters={0x148038c38:[]};self.parameters=[];self.reads=[];self.dispatch=dispatch
  self.shared=self.alloc(128);block=self.block(config);self.write(self.shared+0x20,'<I',len(self.names))
  for j,row in enumerate(globals_['bands']):
   self.map(0x14808d910+j*32,struct.pack('<If',row['mask'],row['cross_section']))
  self.map(0x14808d9c0,struct.pack('<2f',globals_['multipath_distance'],globals_['multipath_multiplier']));self.map(0x147b24698,struct.pack('<f',globals_['reset_time']));self.map(0x147b672f8,bytes(4))
  props=self.base+0x1000;self.m.mem_write(props-16,b'\xa5'*16+bytes(0x408)+b'\xa5'*16);self.m.mem_write(self.sp,bytes(0x100));self.write(self.sp,'<Q',self.stop)
  for reg,value in ((x.UC_X86_REG_RCX,props),(x.UC_X86_REG_RDX,block),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(reg,value)
  self.m.emu_start(0x144154510,self.stop,count=1000000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Radar loader instruction budget')
  if bytes(self.m.mem_read(props-16,16))!=b'\xa5'*16 or bytes(self.m.mem_read(props+0x408,16))!=b'\xa5'*16:raise ValueError('Radar property canary')
  return bytes(self.m.mem_read(props,0x408))
