"""Current complete sampled-ground and point response, original instructions."""
import hashlib,struct
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from radar_observation_gates_oracle import RadarGateOracle
FUNCTIONS=(0x144140320,0x1434ef7f0)
class RadarSampledOracle(RadarGateOracle):
 def __init__(self,repo,binary):
  self.sampled_ranges={};self.kernel_calls={};super().__init__(repo,binary);md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a in FUNCTIONS:
   bounds=self.pe.function(a)
   if bounds is None or bounds[0]!=a:raise ValueError('Sampled kernel start')
   self.sampled_ranges[a]=bounds[1];code=self.pe.read(a,bounds[1]-a);self.map(a,code);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest()
   for ins in md.disasm(code,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      at=ins.address+ins.size+op.mem.disp;n=max(16,op.size);self.map(at,self.pe.read(at,n) if self.pe.offset(at) is not None else bytes(n))
   self.m.hook_add(uc.UC_HOOK_CODE,self.called,begin=a,end=a)
 def called(self,m,address,size,_):self.kernel_calls[hex(address)]=self.kernel_calls.get(hex(address),0)+1
 def evidence(self):return {'kernel_entry_calls':self.kernel_calls,'native_avx_exp_calls':self.native_math.exp_calls if self.native_math else 0}
 def evidence_errors(self):return [] if self.kernel_calls.get(hex(0x1434ef7f0),0) else ['Current fixtures did not exercise the point-response child; add coverage before acceptance']
 def guard(self,m,address,size,_):
  if any(a<=address<e for a,e in self.sampled_ranges.items()):return
  return super().guard(m,address,size,_)
 def evaluate(self,f):
  if len(f)!=1656:raise ValueError('Sampled ground wire')
  props,gates,query,result=(self.base+n for n in (0x1000,0x2000,0x3000,0x4000));self.m.mem_write(props,f[:336]);self.m.mem_write(gates,f[336:444]);self.m.mem_write(query,f[444:764]);self.write(query+0x100,'<QQ',props,gates);self.map(0x14808d900,f[764:1116]);self.map(0x14808da50,struct.pack('<III',1,1,1));self.map(0x148039ea0,bytes(4))
  for j in range(5):self.map(0x400000+j*0x1000,f[1116+j*96:1212+j*96])
  self.m.mem_write(result-16,b'\xa5'*84);self.m.mem_write(result,f[1596:1648]);self.fused=bool(struct.unpack_from('<I',f,1648)[0]);self.m.mem_write(self.sp-0x2000,bytes(0x2100));self.write(self.sp,'<Q',self.stop)
  for name in ['RAX','RBX','RBP','RSI','RDI','R8','R9','R10','R11','R12','R13','R14','R15']:self.m.reg_write(getattr(x,'UC_X86_REG_'+name),0)
  for j in range(16):self.m.reg_write(getattr(x,'UC_X86_REG_XMM'+str(j)),0)
  for reg,v in ((x.UC_X86_REG_RCX,query),(x.UC_X86_REG_RDX,result),(x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(reg,v)
  self.m.emu_start(0x144140320,self.stop,count=20000000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Sampled ground original instruction budget')
  if bytes(self.m.mem_read(result-16,16))!=b'\xa5'*16 or bytes(self.m.mem_read(result+52,16))!=b'\xa5'*16:raise ValueError('Sampled ground result canary')
  return struct.pack('<I',0 if self.m.reg_read(x.UC_X86_REG_RAX)&255 else 1)+bytes(self.m.mem_read(result,52))
