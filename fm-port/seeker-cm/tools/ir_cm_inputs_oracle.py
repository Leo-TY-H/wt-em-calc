"""Current CM geometry/Cy, mass-bank and auxiliary loaders; bounded native state."""
import hashlib,struct
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from ir_manager_properties_oracle import IrFlightPropertiesOracle
STARTS=(0x1437db870,0x1437dbb90,0x143268f30,0x1432695d0,0x1445fa130,0x141cf39c0,
        0x140bae480,0x1413fdbf0,0x14039f4f0,0x14347eec0,0x143629750)
EXTRA={0x14154a9d0}
class IrCmInputsOracle(IrFlightPropertiesOracle):
 def __init__(self,repo,binary):
  self.cm_ranges={};super().__init__(repo,binary);md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a in STARTS:
   bounds=self.pe.function(a)
   if not bounds or bounds[0]!=a:raise ValueError('CM input loader boundary changed')
   self.cm_ranges[a]=bounds[1]
  self.cm_ranges[0x141405f5d]=0x141405fed
  self.cm_ranges[0x1430aa920]=0x1430aaa00
  for a,e in self.cm_ranges.items():
   code=self.pe.read(a,e-a);self.map(a,code);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest()
   for ins in md.disasm(code,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      p=ins.address+ins.size+op.mem.disp;n=max(op.size,16);self.map(p,self.pe.read(p,n) if self.pe.offset(p) is not None else bytes(n))
  #Original data-reference mapping may include allocator BSS. Restore explicit services.
  self.map(0x148036110,struct.pack('<QQ',self.base+0x21000,self.base+0x21000))
  for a in EXTRA:self.map(a,b'\xc3');self.m.hook_add(uc.UC_HOOK_CODE,self.service,begin=a,end=a)
  self.resource_names={};self.resource_calls=[]
 def guard(self,m,a,size,_):
  if a in EXTRA or any(lo<=a<hi for lo,hi in self.cm_ranges.items()):return
  return super().guard(m,a,size,_)
 def service(self,m,a,size,_):
  rcx,rdx,r8,r9=[m.reg_read(reg) for reg in (x.UC_X86_REG_RCX,x.UC_X86_REG_RDX,x.UC_X86_REG_R8,x.UC_X86_REG_R9)];sp=m.reg_read(x.UC_X86_REG_RSP);answer=0
  if a==0x14154a9d0:
   name=self.string(rcx)
   if not name:raise ValueError('Unexpected empty auxiliary effect lookup')
   if name not in self.resource_names:self.resource_names[name]=0x60000000+len(self.resource_names)
   answer=self.resource_names[name];site=hex(struct.unpack('<Q',m.mem_read(sp,8))[0]);record=next((v for v in self.resource_calls if v['name']==name and v['site']==site and v['required']==rdx&255),None)
   if record:record['count']+=1
   else:
    if len(self.resource_calls)>=128:raise ValueError('CM resource-reference diagnostic cap')
    self.resource_calls.append({'name':name,'semantic_identity':hex(answer),'required':rdx&255,'site':site,'count':1})
  elif a in (0x1431d6bb0,0x1431d77e0) and self.string(rcx if a==0x1431d6bb0 else r8)=='%s%d':
   args=rdx if a==0x1431d6bb0 else r9;kind,name,kind2,index=struct.unpack('<I4xQI4xQ',m.mem_read(args,32))
   if kind!=1 or kind2!=3:raise ValueError('CM formatted-key ABI')
   value=(self.string(name)+str(index)).encode();answer=len(value)
   if a==0x1431d77e0:m.mem_write(rcx,value+b'\0')
  else:return super().service(m,a,size,_)
  m.reg_write(x.UC_X86_REG_RAX,answer);m.reg_write(x.UC_X86_REG_RIP,struct.unpack('<Q',m.mem_read(sp,8))[0]);m.reg_write(x.UC_X86_REG_RSP,sp+8)
 def fresh(self,config):
  self.cursor=self.base+0x24000;self.allocations={};self.names={};self.blocks={0x148038c38:{}};self.block_paths={0x148038c38:()};self.block_parameters={0x148038c38:[]};self.parameters=[];self.reads=[];self.lookup_sites={};self.resource_calls=[];self.loader_diagnostics=[]
  self.shared=self.alloc(128);block=self.block(config);self.write(self.shared+0x20,'<I',len(self.names));return block
 def load_globals(self,config):
  self.dispatch=0;block=self.fresh(config);self.invoke(0x1437db870,block,0)
  return {'bytes':bytes(self.m.mem_read(0x147b27710,0x3c)),'keys':list(self.reads),'sites':dict(self.lookup_sites)}
 def load_inputs(self,config,dispatch,canonical,smoke_scale,materials):
  self.dispatch=dispatch;block=self.fresh(config);geometry,mass,aux,context=(self.base+n for n in (0x1000,0x2000,0x3000,0x4000))
  self.m.mem_write(geometry-16,b'\xa5'*16+bytes(0x80)+b'\xa5'*16);self.invoke(0x1437dbb90,geometry,block)
  self.m.mem_write(mass-16,b'\xa5'*16+bytes(0x48)+b'\xa5'*16);self.invoke(0x1445fa130,mass,block)
  self.m.mem_write(aux-16,b'\xa5'*16+bytes(0xc8)+b'\xa5'*16);self.m.reg_write(x.UC_X86_REG_R15,aux);self.m.reg_write(x.UC_X86_REG_RSP,self.sp);self.m.emu_start(0x141405f5d,0x141405fed,count=10000)
  self.m.mem_write(context,bytes(0x80));self.write(context,'<Q',block);self.write(context+0x18,'<f',smoke_scale);self.write(context+0x70,'<Q',block)
  world=self.alloc(0x680);manager=self.alloc(0x60);records=self.alloc(len(materials)*0x188)
  self.map(0x147bbe898,struct.pack('<Q',world));self.write(world+0x678,'<Q',manager);self.write(manager+0x40,'<Q',records);self.write(manager+0x50,'<I',len(materials))
  for j,row in enumerate(materials):
   self.write(records+j*0x188,'<Q',self.text(row['name']));self.write(records+j*0x188+0xa9,'<BB',row['isWater'],row['isUnit'])
  self.bank_membership={};self.map(0x147bb0550,bytes(0x260))
  for bank,predicate in ((0x147bb0680,0x14347eec0),(0x147bb0550,0x143629750)):
   self.invoke(predicate,block,0);present=bool(self.m.reg_read(x.UC_X86_REG_RAX)&255);self.bank_membership[hex(bank)]={'predicate':hex(predicate),'present':present}
   if present:
    chunk=self.alloc(8);self.write(chunk,'<Q',1);self.map(bank+0x38,struct.pack('<Q',chunk));self.map(bank+0x98,struct.pack('<I',1))
  self.m.reg_write(x.UC_X86_REG_R8,context);self.invoke(0x140bae480,aux,0)
  images=[bytearray(self.m.mem_read(geometry,0x80)),bytearray(self.m.mem_read(mass,0x48)),bytearray(self.m.mem_read(aux,0xc8))];regions=[]
  for address,length in ((geometry,0x80),(mass,0x48),(aux,0xc8)):
   if bytes(self.m.mem_read(address-16,16))!=b'\xa5'*16 or bytes(self.m.mem_read(address+length,16))!=b'\xa5'*16:raise ValueError('CM input record canary')
  descriptors=[(0,0x68,12,8,12),(1,0x30,12,8,12),*( (2,o,16,16,20) for o in (0x20,0x38,0x50,0x68))]
  for number,(which,offset,stride,count_offset,capacity_offset) in enumerate(descriptors):
   image=images[which];pointer=struct.unpack_from('<Q',image,offset)[0];count=struct.unpack_from('<I',image,offset+count_offset)[0];capacity=struct.unpack_from('<I',image,offset+capacity_offset)[0]
   if count>capacity or count>4096 or (count and not pointer):raise ValueError('CM child vector bounds')
   data=bytes(self.m.mem_read(pointer,count*stride)) if count else b'';identity=canonical+0x10000+number*0x10000 if pointer else 0;struct.pack_into('<Q',image,offset,identity)
   if which==2:struct.pack_into('<Q',image,offset+8,0x5fff0000)
   regions.append({'owner':which,'field_offset':offset,'address':identity,'count':count,'capacity':capacity,'stride':stride,'data':data})
  return [bytes(v) for v in images],regions
