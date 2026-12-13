"""Original current terrain functions with explicit uniform-zero compressed data."""
import hashlib,struct
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from native_oracle import Oracle
from flat_world_lift import FUNCTIONS,LEAF
class FlatWorldOracle(Oracle):
 def __init__(self,repo,binary):
  self.flat_ranges={};super().__init__(repo,binary);self.hashes={};self.steps=0;self.retry=None;self.rows=[];self.zero_ranges=[];self.hits=0;self.heights=0;self.calls={};self.zero_pages=set();md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a in FUNCTIONS:
   end=LEAF[a] if a in LEAF else self.pe.function(a)[1];self.flat_ranges[a]=end;code=self.pe.read(a,end-a);self.map(a,code);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest()
   for ins in md.disasm(code,a):
    self.rows.append(ins.address)
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      at=ins.address+ins.size+op.mem.disp;n=max(16,op.size);self.map(at,self.pe.read(at,n) if self.pe.offset(at) is not None else bytes(n))
   self.m.hook_add(uc.UC_HOOK_CODE,self.entry,begin=a,end=a)
  self.rows.sort();self.m.hook_add(uc.UC_HOOK_CODE,self.count);self.m.hook_add(uc.UC_HOOK_MEM_READ_UNMAPPED,self.zeros);self.map(0x100000,bytes(4096));self.map(0x102000,bytes(4096));self.map(0x200000,bytes(8192))
 def guard(self,m,address,size,_):
  if any(a<=address<end for a,end in self.flat_ranges.items()):return
  return super().guard(m,address,size,_)
 def count(self,m,address,size,_):
  # A lazy zero-page fault can restart translation at the same instruction.
  # Count its successful architectural instruction once, not twice.
  retry=self.retry;self.retry=None
  if retry!=address:self.steps+=1
 def entry(self,m,address,size,_):self.calls[hex(address)]=self.calls.get(hex(address),0)+1
 def zeros(self,m,access,address,size,value,_):
  if not any(a<=address and address+size<=a+n for a,n in self.zero_ranges):return False
  self.retry=m.reg_read(x.UC_X86_REG_RIP)
  for page in range(address&~4095,((address+size-1)&~4095)+1,4096):
   if page not in self.pages:self.map(page,bytes(4096));self.zero_pages.add(page)
  if len(self.zero_pages)>2048:raise ValueError('Flat oracle resident zero-page ceiling')
  return True
 def evidence(self):return {'native_entries':self.calls,'ray_hits':self.hits,'height_samples':self.heights,'resident_zero_pages':len(self.zero_pages),'comparison_includes_exact_instruction_count':True}
 def evidence_errors(self):return [] if self.hits and self.heights and self.calls.get(hex(0x143bf6b40)) and self.calls.get(hex(0x143bf6530)) else ['Flat corpus did not exercise ray-cell hits and height-normal interpolation']
 def evaluate(self,f):
  if len(f)!=112:raise ValueError('Flat terrain wire')
  values=struct.unpack_from('<8f2IB',f);lowx,lowz,highx,highz,ox,oz,cell,quant,nx,nz,shift=values;block=1<<shift;cols=(nx+block-1)//block;rows=(nz+block-1)//block
  header=bytearray(256);struct.pack_into('<8f',header,0,lowx,0.,lowz,0.,highx,0.,highz,0.);struct.pack_into('<4f',header,0x40,lowx,lowz,highx,highz);struct.pack_into('<6f',header,0x50,lowx,0.,lowz,highx,0.,highz);struct.pack_into('<2f',header,0x68,ox,oz);struct.pack_into('<f',header,0x78,cell);struct.pack_into('<f2I',header,0x84,quant,nx,nz);struct.pack_into('<2Q',header,0xd8,0x3000000000,0x4000000000);header[0xe8]=shift;header[0xea]=block-1;header[0xeb]=2*shift;struct.pack_into('<H',header,0xec,cols)
  self.zero_ranges=[(0x3000000000,cols*rows*4),(0x4000000000,cols*rows*(1<<(2*shift)))];self.m.mem_write(0x100000,bytes(header));self.m.mem_write(0x102000,bytes(96));self.m.mem_write(0x200000,bytes(8192));sp=0x201ef8;self.write(sp,'<Q',self.stop);kind,normal,cull=struct.unpack_from('<3I',f,44);self.steps=0
  self.retry=None;self.m.mem_write(0x102000,f[56:68]);self.m.mem_write(0x102010,f[68:80]);self.m.mem_write(0x102020,f[80:84]);self.m.mem_write(0x102030,f[96:108]);self.m.mem_write(0x102040,f[84:92]);self.m.mem_write(0x102048,f[92:96])
  for reg in ('RAX','RBX','RCX','RDX','RBP','RSI','RDI','R8','R9','R10','R11','R12','R13','R14','R15'):self.m.reg_write(getattr(x,'UC_X86_REG_'+reg),0)
  for j in range(16):self.m.reg_write(getattr(x,'UC_X86_REG_XMM'+str(j)),0)
  self.m.reg_write(x.UC_X86_REG_EFLAGS,2)
  if kind:args=((x.UC_X86_REG_RDX,0x102040),(x.UC_X86_REG_R8,0x102048),(x.UC_X86_REG_R9,0x102030 if normal else 0));entry=0x143bf1660
  else:
   args=((x.UC_X86_REG_RDX,0x102000),(x.UC_X86_REG_R8,0x102010),(x.UC_X86_REG_R9,0x102020));self.write(sp+0x28,'<Q',0x102030 if normal else 0);self.write(sp+0x30,'<B',bool(cull));entry=0x143bf1b00
  for reg,value in ((x.UC_X86_REG_RCX,0x100000),(x.UC_X86_REG_RSP,sp),(x.UC_X86_REG_MXCSR,0x1f80),*args):self.m.reg_write(reg,value)
  self.m.emu_start(entry,self.stop,count=struct.unpack_from('<I',f,108)[0]);hit=bool(self.m.reg_read(x.UC_X86_REG_RAX)&255)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Flat terrain original instruction budget')
  if hit:
   if kind:
    self.heights+=1
    if struct.unpack('<f',self.m.mem_read(0x102048,4))[0]!=0.:raise ValueError('Uniform-zero native height is not zero')
   else:self.hits+=1
  return struct.pack('<2I',0,hit)+bytes(self.m.mem_read(0x102020,4))+bytes(self.m.mem_read(0x102048,4))+bytes(self.m.mem_read(0x102030,12))+bytes(4)+struct.pack('<Q',self.steps)
