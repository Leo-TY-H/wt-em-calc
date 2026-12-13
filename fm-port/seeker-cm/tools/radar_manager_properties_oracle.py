"""Complete current radar0x710 FlightProps constructor and loader."""
import hashlib,struct
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from ir_manager_properties_oracle import IrFlightPropertiesOracle
RANGES={0x145520410:0x1455205aa,0x1455205b0:0x1455211b2}
class RadarFlightPropertiesOracle(IrFlightPropertiesOracle):
 def __init__(self,repo,binary):
  self.parent_ranges=RANGES;self.source_symbols={};self.name_relocations=[];self.source_names=None;super().__init__(repo,binary);md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a,e in RANGES.items():
   if self.pe.function(a)!=(a,e):raise ValueError('Radar parent constructor/loader boundary')
   data=self.pe.read(a,e-a);self.map(a,data);self.hashes[hex(a)]=hashlib.sha256(data).hexdigest()
   for ins in md.disasm(data,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      at=ins.address+ins.size+op.mem.disp;self.map(at,self.pe.read(at,256) if self.pe.offset(at) is not None else bytes(256))
  self.map(0x14074c990,b'\xc3');self.m.hook_add(uc.UC_HOOK_CODE,self.service,begin=0x14074c990,end=0x14074c990);self.map(0x148036110,struct.pack('<QQ',self.base+0x21000,self.base+0x21000))
 def guard(self,m,address,size,_):
  if address==0x14074c990 or any(a<=address<e for a,e in self.parent_ranges.items()):return
  return super().guard(m,address,size,_)
 def service(self,m,address,size,_):
  answer=None
  if address==0x22001f218 and self.creating_props:
   if m.reg_read(x.UC_X86_REG_RDX)!=0x710:raise ValueError('Radar FlightProps allocation differs')
   answer=self.base+0x1000
  elif address==0x14074c990:
   name=self.string(m.reg_read(x.UC_X86_REG_RDX));resolved=self.source_names is not None and name in self.source_names
   if resolved:
    value=self.source_names[name]
    if not isinstance(value,int) or not -1<=value<0x80000000:raise ValueError('Source name identity signed domain')
   else:
    if name not in self.source_symbols:self.source_symbols[name]=0x60000000+len(self.source_symbols)
    value=self.source_symbols[name]
   self.name_relocations.append({'field_offset':0x20,'name':name,'value':value,'resolved':resolved,'kind':'named_source_identity','consumer':'14552623a..14552623e copies to signature record+38'})
   answer=value&0xffffffff
  if answer is None:return super().service(m,address,size,_)
  sp=m.reg_read(x.UC_X86_REG_RSP);m.reg_write(x.UC_X86_REG_RAX,answer);m.reg_write(x.UC_X86_REG_RIP,struct.unpack('<Q',m.mem_read(sp,8))[0]);m.reg_write(x.UC_X86_REG_RSP,sp+8)
 def load_parent(self,config,globals_,dispatch=0,canonical_base=0x70000000):
  if config.get('radarSeeker',{}).get('name') is not None:raise ValueError('Named radar mode registry remains an explicit resource producer')
  self.cursor=self.base+0x24000;self.allocations={};self.names={};self.blocks={0x148038c38:{}};self.block_paths={0x148038c38:()};self.block_parameters={0x148038c38:[]};self.parameters=[];self.reads=[];self.dispatch=dispatch;self.lookup_sites={};self.loader_diagnostics=[];self.name_relocations=[];self.source_names=globals_.get('source_names')
  self.shared=self.alloc(128);block=self.block(config);self.write(self.shared+0x20,'<I',len(self.names));self.map(0x147b672f8,bytes(4))
  for j,row in enumerate(globals_['bands']):self.map(0x14808d910+j*32,struct.pack('<If',row['mask'],row['cross_section']))
  self.map(0x14808d9c0,struct.pack('<2f',globals_['multipath_distance'],globals_['multipath_multiplier']));self.map(0x147b24698,struct.pack('<f',globals_['reset_time']))
  props=self.base+0x1000;self.m.mem_write(props-16,b'\xa5'*16+bytes(0x710)+b'\xa5'*16);self.creating_props=True
  try:self.invoke(0x145520410,self.base+0x21000,0)
  finally:self.creating_props=False
  if self.m.reg_read(x.UC_X86_REG_RAX)!=props:raise ValueError('Radar parent constructor identity')
  self.invoke(0x1455205b0,props,block)
  if bytes(self.m.mem_read(props-16,16))!=b'\xa5'*16 or bytes(self.m.mem_read(props+0x710,16))!=b'\xa5'*16:raise ValueError('Radar parent property canary')
  image=bytearray(self.m.mem_read(props,0x710));regions=[]
  descriptors=((0x58,12,8,12),(0x68,108,16,20),(0x4f0,12,8,12),(0x500,12,8,12),(0x540,12,8,12),(0x5a0,12,8,12))
  for ordinal,(offset,stride,count_offset,capacity_offset) in enumerate(descriptors):
   pointer=struct.unpack_from('<Q',image,offset)[0];count=struct.unpack_from('<I',image,offset+count_offset)[0];capacity=struct.unpack_from('<I',image,offset+capacity_offset)[0]
   if count>capacity or count>4096 or (count and not pointer) or count*stride>0x10000:raise ValueError('Radar property region extent')
   data=bytes(self.m.mem_read(pointer,count*stride)) if count else b'';canonical=canonical_base+0x10000+ordinal*0x10000 if pointer else 0;struct.pack_into('<Q',image,offset,canonical);regions.append({'address':canonical,'field_offset':offset,'count':count,'capacity':capacity,'stride':stride,'data':data})
  struct.pack_into('<Q',image,0x70,0x5fff0000)
  return bytes(image),regions,list(self.name_relocations)
