"""Current motor loader over explicit decoded DataBlock/name/format services.

Fresh zeroed destination, no factor tables. Original four-motor/impulse selection
and all scalar calculations execute. Raw BLK parsing is not certified here.
"""
import hashlib,re,struct
import capstone as cs
from unicorn import x86_const as x
from signature_loader_oracle import SignatureLoaderOracle
RANGES={0x143c3dac0:0x143c3e678,0x143c3e680:0x143c3f7e4}
class MotorLoaderOracle(SignatureLoaderOracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary);md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a,e in RANGES.items():
   code=self.pe.read(a,e-a);self.map(a,code);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest()
   for ins in md.disasm(code,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      addr=ins.address+ins.size+op.mem.disp;self.map(addr,self.pe.read(addr,256) if self.pe.offset(addr) is not None else bytes(256))
  # Explicit allocator/TLS services, installed after mapping BSS references.
  self.map(0x148036118,struct.pack('<Q',self.base+0x21000));self.map(0x147b64024,bytes(4))
  self.m.reg_write(x.UC_X86_REG_GS_BASE,self.base+0x70000);self.write(self.base+0x70058,'<Q',self.base+0x70100);self.write(self.base+0x70100,'<Q',self.base+0x70200)
  self.write(self.base+0x70208,'<B',1);self.write(self.base+0x70360,'<Q',self.base+0x21000)
 def guard(self,m,address,size,_):
  if any(a<=address<e for a,e in RANGES.items()):return
  return super().guard(m,address,size,_)
 def block(self,config,name=''):
  if len(self.blocks)>=128:raise ValueError('Decoded motor block limit')
  p=self.alloc(32);self.blocks[p]=config;params=[];children=[]
  for key,value in config.items():
   if key not in self.names:self.names[key]=len(self.names)+1
   if isinstance(value,dict):children.append((key,value))
   elif isinstance(value,list) and value and isinstance(value[0],dict):children.extend((key,v) for v in value)
   elif isinstance(value,list) and value and isinstance(value[0],(list,str)):params.extend((key,v) for v in value)
   else:params.append((key,value))
  child_ptrs=[self.block(v,k) for k,v in children];records=bytearray();extra=bytearray()
  for key,value in params:
   if isinstance(value,bool):kind=9;payload=int(value)
   elif type(value)is int:
    if not -(1<<31)<=value<(1<<31):raise ValueError('Motor integer outside native int32')
    kind=2;payload=value&0xffffffff
   elif isinstance(value,float):kind=3;payload=struct.unpack('<I',struct.pack('<f',value))[0]
   elif isinstance(value,list) and 2<=len(value)<=4 and all(isinstance(v,(int,float)) for v in value):
    kind=len(value)+2;payload=len(extra);extra.extend(struct.pack('<'+'f'*len(value),*value))
   elif isinstance(value,str):
    # Strings use supplied typed services; the motor routines do not decode
    # their raw payload. The original key/name record still exists for queries.
    kind=1;payload=0
   else:raise ValueError('Unsupported decoded motor value '+key)
   records.extend(struct.pack('<II',(kind<<24)|self.names[key],payload))
  data=records+extra+b''.join(struct.pack('<Q',v) for v in child_ptrs);desc=self.alloc(16);array=self.alloc(max(8,len(data)))
  self.m.mem_write(array,bytes(data) if data else bytes(8));self.write(desc,'<QI',array,len(data));self.write(p,'<QIHHiiQ',self.shared,self.names[name]+1 if name else 0,len(params),len(children),-1,-1,desc)
  return p
 def service(self,m,address,size,_):
  if address in (0x1431d6bb0,0x1431d77e0):
   rcx=m.reg_read(x.UC_X86_REG_RCX);rdx=m.reg_read(x.UC_X86_REG_RDX);r8=m.reg_read(x.UC_X86_REG_R8);r9=m.reg_read(x.UC_X86_REG_R9)
   fmt=self.string(rcx if address==0x1431d6bb0 else r8);args=rdx if address==0x1431d6bb0 else r9
   if re.fullmatch(r'(impulse|propulsion|propulsionFactor)%[di]',fmt):
    kind,value=struct.unpack('<I4xQ',m.mem_read(args,16))
    if kind!=3:raise ValueError('Motor key formatting type')
    data=(fmt%value).encode()
    if address==0x1431d77e0:m.mem_write(rcx,data+b'\0')
    sp=m.reg_read(x.UC_X86_REG_RSP);m.reg_write(x.UC_X86_REG_RAX,len(data));m.reg_write(x.UC_X86_REG_RIP,struct.unpack('<Q',m.mem_read(sp,8))[0]);m.reg_write(x.UC_X86_REG_RSP,sp+8);return
  return super().service(m,address,size,_)
 def load_motors(self,config,mode_flags):
  self.cursor=self.base+0x24000;self.names={};self.blocks={};self.parameters=[];self.reads=[];self.dispatch=0
  self.shared=self.alloc(128);block=self.block(config);self.write(self.shared+0x20,'<I',len(self.names))
  if self.cursor>=self.base+0x65000:raise ValueError('Motor arena reaches reserved TLS region')
  props=self.base+0x1000;self.m.mem_write(props-16,b'\xa5'*16+bytes(0x1f0)+b'\xa5'*16);self.map(0x147bc8960,struct.pack('<I',mode_flags))
  self.m.mem_write(self.sp,bytes(0x100));self.write(self.sp,'<Q',self.stop)
  for reg,v in ((x.UC_X86_REG_RCX,props),(x.UC_X86_REG_RDX,block),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(reg,v)
  self.m.emu_start(0x143c3dac0,self.stop,count=300000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Motor loader instruction budget')
  if bytes(self.m.mem_read(props-16,16))!=b'\xa5'*16 or bytes(self.m.mem_read(props+0x1f0,16))!=b'\xa5'*16:raise ValueError('Motor output canary')
  packet=bytes(self.m.mem_read(props,0x1f0))
  if struct.unpack_from('<I',packet,0x1b8)[0]:raise ValueError('Factor tables require retained pointed-to rows')
  return packet
