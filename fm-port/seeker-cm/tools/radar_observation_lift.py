"""Mechanically lower current sampled radar ground functions to labelled C++.

Generation is part of the root-coordinated end batch. Every accepted instruction
is emitted with its VA; unsupported instructions stop generation. No numerical
execution, benchmark, scene policy or analytical substitution occurs here.
"""
import hashlib,json,struct,sys
from pathlib import Path
import capstone as cs
from common import ROOT,current_pe,references,sha
FUNCTIONS={0x144140320:'sampled_ground',0x1434ef7f0:'ground_point_response'}
REGISTERS={}
for index,names in enumerate((('rax','eax','ax','al','ah'),('rcx','ecx','cx','cl','ch'),('rdx','edx','dx','dl','dh'),('rbx','ebx','bx','bl','bh'),('rsp','esp','sp','spl'),('rbp','ebp','bp','bpl'),('rsi','esi','si','sil'),('rdi','edi','di','dil'))):
 for name in names:REGISTERS[name]=(index,8 if name.endswith('h') else 0)
for index in range(8,16):
 for suffix in ('','d','w','b'):REGISTERS['r'+str(index)+suffix]=(index,0)
class Lower:
 def __init__(self,pe,functions=None,leaf_ranges=None,header='radar_observation_machine.h',namespace='radar_lift'):
  self.pe=pe;self.functions=FUNCTIONS if functions is None else functions;self.leaf_ranges=leaf_ranges or {};self.header=header;self.namespace=namespace;self.constants={};self.globals={};self.calls=set();self.hashes={};self.counts={};self.md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);self.md.detail=True
 def integer(self,value):return hex(value&0xffffffffffffffff)+'ull'
 def reg(self,ins,op):
  name=ins.reg_name(op.reg)
  if name.startswith('xmm'):return 'm.x['+name[3:]+']'
  index,shift=REGISTERS[name];return f'm.reg({index},{op.size},{shift})'
 def address(self,ins,op):
  mem=op.mem
  if mem.segment:raise ValueError('Segmented memory is not in numeric ground kernel')
  parts=[]
  if mem.base:
   if mem.base==cs.x86.X86_REG_RIP:
    address=ins.address+ins.size+mem.disp;section=next((s for s in self.pe.sections if s['va']<=address<s['va']+max(s['size'],s['virtual_size'])),None)
    if not section:raise ValueError('Unknown RIP source')
    if ins.mnemonic!='lea':
     if section['name']=='.rdata':self.constants[(address,op.size)]=self.pe.read(address,op.size)
     else:self.globals[hex(address)]=max(op.size,self.globals.get(hex(address),0))
    return self.integer(address)
   name=ins.reg_name(mem.base);parts.append('m.g['+str(REGISTERS[name][0])+']')
  if mem.index:parts.append('m.g['+str(REGISTERS[ins.reg_name(mem.index)][0])+']*'+str(mem.scale)+'ull')
  if not parts:parts=['0ull']
  text='+'.join(parts)
  if mem.disp:text+=('+' if mem.disp>0 else '-')+self.integer(abs(mem.disp))
  return '('+text+')'
 def scalar(self,ins,op):
  if op.type==cs.x86.X86_OP_IMM:return self.integer(op.imm)
  if op.type==cs.x86.X86_OP_REG:return self.reg(ins,op)
  if op.type==cs.x86.X86_OP_MEM:return f'm.read({self.address(ins,op)},{op.size})'
  raise ValueError('Scalar operand')
 def vector(self,ins,op):
  if op.type==cs.x86.X86_OP_REG:return self.reg(ins,op)
  if op.type==cs.x86.X86_OP_MEM:return f'm.readv({self.address(ins,op)},{op.size})'
  raise ValueError('Vector operand')
 def store(self,ins,op,value):
  if op.type==cs.x86.X86_OP_REG:
   name=ins.reg_name(op.reg);index,shift=REGISTERS[name];return f'm.reg({index},{op.size},{shift},{value});'
  if op.type==cs.x86.X86_OP_MEM:return f'm.write({self.address(ins,op)},{value},{op.size});'
  raise ValueError('Scalar destination')
 def emit(self,ins):
  k=ins.mnemonic;o=ins.operands;get=lambda i:self.scalar(ins,o[i]);vec=lambda i:self.vector(ins,o[i]);put=lambda v:self.store(ins,o[0],v)
  if k=='nop':return ''
  if k in ('mov','movabs','movzx'):return put(get(1))
  if k=='movsxd':return put(f'extend_signed({get(1)},{o[1].size})')
  if k=='lea':return put(self.address(ins,o[1]))
  if k=='push':return 'm.push('+get(0)+');'
  if k=='pop':return put('m.pop()')
  if k=='ret':return 'm.pop();return !m.failed;'
  if k in ('movaps','movups','movdqa'):
   if o[0].type==cs.x86.X86_OP_MEM:return f'm.writev({self.address(ins,o[0])},{vec(1)},16);'
   return vec(0)+'='+vec(1)+';'
  if k=='movss':
   if o[0].type==cs.x86.X86_OP_MEM:return f'm.write({self.address(ins,o[0])},{vec(1)}.v[0],4);'
   if o[1].type==cs.x86.X86_OP_MEM:return vec(0)+'='+vec(1)+';'
   return vec(0)+'.v[0]='+vec(1)+'.v[0];'
  if k in ('movsd','movq','movlps'):
   if o[0].type==cs.x86.X86_OP_MEM:return f'm.write({self.address(ins,o[0])},{vec(1)}.q(),8);'
   if o[0].type==cs.x86.X86_OP_REG and not ins.reg_name(o[0].reg).startswith('xmm'):return put(vec(1)+'.q()')
   if o[1].type==cs.x86.X86_OP_REG and not ins.reg_name(o[1].reg).startswith('xmm'):return '{Vector value;value.q(0,'+get(1)+');'+vec(0)+'=value;}'
   source=vec(1)
   if k=='movq' or k=='movsd' and o[1].type==cs.x86.X86_OP_MEM:return '{Vector value;value.q(0,'+source+'.q());'+vec(0)+'=value;}'
   return vec(0)+'.q(0,'+source+'.q());'
  if k=='movd':
   if o[0].type==cs.x86.X86_OP_REG and ins.reg_name(o[0].reg).startswith('xmm'):return '{Vector value;value.v[0]=unsigned('+get(1)+');'+vec(0)+'=value;}'
   return put(vec(1)+'.v[0]')
  if k in ('addss','subss','mulss','divss','minss','maxss','addps','subps','mulps','divps','minps','maxps'):
   kind={'add':0,'sub':1,'mul':2,'div':3,'min':4,'max':5}[k[:3]];return f'{vec(0)}=arithmetic({vec(0)},{vec(1)},{kind},{str(k.endswith("ps")).lower()});'
  if k in ('andps','orps','xorps','andnps','pand','pxor','pandn'):
   kind={'andps':0,'orps':1,'xorps':2,'andnps':3,'pand':0,'pxor':2,'pandn':3}[k];return f'{vec(0)}=bits({vec(0)},{vec(1)},{kind});'
  if k in ('psubd','pcmpeqd'):return f'{vec(0)}='+('packed_subtract' if k=='psubd' else 'packed_equal')+f'({vec(0)},{vec(1)});'
  if k in ('paddd','pmulld'):return f'{vec(0)}='+('packed_add' if k=='paddd' else 'packed_multiply')+f'({vec(0)},{vec(1)});'
  if k=='psrld':return f'{vec(0)}=packed_shift_right({vec(0)},{get(1) if o[1].type==cs.x86.X86_OP_IMM else vec(1)+".q()"});'
  if k=='cvttps2dq':return f'{vec(0)}=packed_integer({vec(1)});'
  if k=='cvtdq2ps':return f'{vec(0)}=signed_dwords_to_float({vec(1)});'
  if k in ('cvtsi2ss','cvtsi2sd'):return f'{vec(0)}.'+('f' if k.endswith('ss') else 'd')+f'(0,'+('integer_float' if k.endswith('ss') else 'integer_double')+f'({get(1)},{o[1].size}));'
  if k=='cvttss2si':return put(f'truncate_integer({vec(1)}.f(0),{o[0].size})')
  if k=='cvtss2sd':return f'{vec(0)}.d(0,double({vec(1)}.f(0)));'
  if k=='cvtsd2ss':return f'{vec(0)}.f(0,float({vec(1)}.d()));'
  if k in ('mulsd','subsd','divsd','addsd'):
   symbol={'mulsd':'*','subsd':'-','divsd':'/','addsd':'+'}[k];return f'{vec(0)}.d(0,{vec(0)}.d(){symbol}{vec(1)}.d());'
  if k=='shufps':return f'{vec(0)}=shuffle({vec(0)},{vec(1)},unsigned({get(2)}));'
  if k=='pshufd':return f'{vec(0)}=shuffle_dwords({vec(1)},unsigned({get(2)}));'
  if k=='movshdup':return f'{vec(0)}=shuffle_dwords({vec(1)},0xf5u);'
  if k=='unpckhpd':return '{Vector a='+vec(0)+',b='+vec(1)+';'+vec(0)+'={{a.v[2],a.v[3],b.v[2],b.v[3]}};}'
  if k=='insertps':return f'{vec(0)}=insert({vec(0)},{vec(1)},unsigned({get(2)}),{str(o[1].type==cs.x86.X86_OP_MEM).lower()});'
  if k=='pinsrd':return vec(0)+'.v['+str(o[2].imm&3)+']=unsigned('+get(1)+');'
  if k=='extractps':return put(vec(1)+'.v['+str(o[2].imm&3)+']')
  if k=='movmskps':return '{Vector v='+vec(1)+';'+put('(v.v[0]>>31)|((v.v[1]>>31)<<1)|((v.v[2]>>31)<<2)|((v.v[3]>>31)<<3)')+'}'
  if k=='blendvps':return f'{vec(0)}=blend({vec(0)},{vec(1)},{vec(2) if len(o)>2 else "m.x[0]"});'
  if k=='blendps':return f'{vec(0)}=blend({vec(0)},{vec(1)},unsigned({get(2)}));'
  if k in ('cmpltss','cmpless'):return f'{vec(0)}=scalar_compare({vec(0)},{vec(1)},{str(k=="cmpless").lower()});'
  if k in ('cmpltps','cmpleps','cmpeqps'):return f'{vec(0)}=packed_compare({vec(0)},{vec(1)},{dict(cmpltps=0,cmpleps=1,cmpeqps=2)[k]});'
  if k=='sqrtss':return f'{vec(0)}.f(0,__builtin_sqrtf({vec(1)}.f(0)));'
  if k in ('roundps','roundss'):
   mode=o[2].imm&7
   if mode not in (1,2,3):raise ValueError('Unsupported floating rounding mode')
   return f'{vec(0)}=rounded({vec(0)},{vec(1)},{mode},{str(k=="roundps").lower()});'
  if k=='ucomiss':return f'm.compare({vec(0)}.f(0),{vec(1)}.f(0));'
  if k=='cmp':return f'm.compare({get(0)},{get(1)},{o[0].size});'
  if k=='test':return f'm.logic({get(0)}&{get(1)},{o[0].size});'
  if k=='not':return put('~'+get(0))
  if k in ('xor','and','or'):
   symbol={'xor':'^','and':'&','or':'|'}[k];return '{U64 value='+get(0)+symbol+get(1)+';'+put('value')+f'm.logic(value,{o[0].size});'+'}'
  if k in ('inc','dec'):return '{U64 value=m.increment('+get(0)+f',{o[0].size},'+str(k=='dec').lower()+');'+put('value')+'}'
  if k in ('add','sub'):
   return '{U64 value=m.addsub('+get(0)+','+get(1)+f',{o[0].size},'+str(k=='sub').lower()+');'+put('value')+'}'
  if k in ('shl','shr','sar'):
   return '{U64 value=m.shift('+get(0)+','+get(1)+','+str(o[0].size)+','+str(k=='shl').lower()+','+str(k=='sar').lower()+');'+put('value')+'}'
  if k=='imul':return '{U64 value=m.multiply('+get(1 if len(o)==3 else 0)+','+get(2 if len(o)==3 else 1)+f',{o[0].size});'+put('value')+'}'
  if k=='tzcnt':return '{U64 value='+get(1)+f'&Machine::mask({o[0].size});unsigned count=0;if(!value)count={o[0].size*8};else while(!(value&(1ull<<count)))++count;m.carry=value==0;m.zero=count==0;'+put('count')+'}'
  conditions={'ja':'!m.carry&&!m.zero','jae':'!m.carry','jb':'m.carry','jbe':'m.carry||m.zero','je':'m.zero','jne':'!m.zero','jl':'m.sign!=m.overflow','jle':'m.zero||(m.sign!=m.overflow)','jg':'!m.zero&&(m.sign==m.overflow)','jge':'m.sign==m.overflow'}
  if k in conditions:return f'if({conditions[k]})goto L{ins.operands[0].imm:x};'
  if k=='jmp':return 'goto L'+format(o[0].imm,'x')+';'
  if k.startswith('set') and 'j'+k[3:] in conditions:return put('('+conditions['j'+k[3:]]+')')
  if k.startswith('cmov') and 'j'+k[4:] in conditions:
   condition=conditions['j'+k[4:]];return '{U64 value='+get(1)+f';if({condition})'+put('value')+('else '+put(get(0)) if o[0].size==4 else '')+'}'
  if k=='call':
   if o[0].type!=cs.x86.X86_OP_IMM:raise ValueError('Indirect call in numeric kernel')
   target=o[0].imm;self.calls.add(hex(target))
   if target in self.functions:return f'm.push({self.integer(ins.address+ins.size)});if(!{self.functions[target]}(m))return false;'
   if target==0x146c2f9a0:return 'm.x[0].f(0,response_exp(m.x[0].f(0),m.fused));'
   if target==0x146c70c90:return 'm.x[0].f(0,response_asin(m.x[0].f(0)));'
   if target==0x14413d810:return 'if(!gates(m))return false;'
   if target in (0x1430e72a0,0x1430ea540,0x1430ea620):return 'm.failed=true;return false; // profiling service requires an explicit binding'
   raise ValueError('Unsupported numeric child '+hex(target))
  raise ValueError(f'Unsupported instruction {ins.address:x} {k} {ins.op_str}')
 def function(self,start,name):
  bounds=(start,self.leaf_ranges[start]) if start in self.leaf_ranges else self.pe.function(start)
  if bounds is None or bounds[0]!=start:raise ValueError('Function start mismatch')
  code=self.pe.read(start,bounds[1]-start);self.hashes[hex(start)]=hashlib.sha256(code).hexdigest();instructions=list(self.md.disasm(code,start));self.counts[hex(start)]=len(instructions)
  targets={start};index={i.address:j for j,i in enumerate(instructions)}
  for j,i in enumerate(instructions):
   if i.mnemonic.startswith('j'):
    if i.operands[0].type!=cs.x86.X86_OP_IMM or i.operands[0].imm not in index:raise ValueError('Nonlocal branch')
    targets.add(i.operands[0].imm)
   if i.mnemonic in ('call','jmp','ret') or i.mnemonic.startswith('j'):
    if j+1<len(instructions):targets.add(instructions[j+1].address)
  lines=['bool '+name+'(Machine& m){']
  for j,i in enumerate(instructions):
   if i.address in targets:
    end=j+1
    while end<len(instructions) and instructions[end].address not in targets:end+=1
    lines.append(f'L{i.address:x}: if(!m.step({end-j}))return false;')
   lines.append(f'// {i.address:x}: {i.mnemonic} {i.op_str}\n'+self.emit(i))
  lines.append('m.failed=true;return false;}');return '\n'.join(lines)
 def source(self):
  bodies=[self.function(a,n) for a,n in self.functions.items()];constants=[];pages={}
  # Merge the smallest span covering referenced immutable bytes within each
  # page. This avoids duplicate literals and allows a small region lookup cache;
  # no executable/global pages or unrelated reference tree are copied.
  for address,size in self.constants:
   page=address>>12;low,high=pages.get(page,(address,address+size));pages[page]=(min(low,address),max(high,address+size))
  self.constant_spans=[(low,self.pe.read(low,high-low)) for low,high in sorted(pages.values())]
  for j,(address,data) in enumerate(self.constant_spans):constants.append('static const U8 constant'+str(j)+'[]={'+','.join(str(v) for v in data)+'};')
  constants.append('unsigned append_constants(Region* out,unsigned capacity){if(capacity<'+str(len(self.constant_spans))+')return 0;')
  for j,(address,data) in enumerate(self.constant_spans):constants.append(f'out[{j}]={{0x{address:x}ull,const_cast<U8*>(constant{j}),{len(data)},false}};')
  constants.append('return '+str(len(self.constant_spans))+';}')
  prototypes=['bool '+name+'(Machine&);' for name in self.functions.values()]
  return '#include "../../fm-port/seeker-cm/'+self.header+'"\nnamespace wt_sensor {namespace '+self.namespace+' {\n'+'\n'.join(prototypes+constants+bodies)+'\n}}\n'
def main():
 ref,binary=map(Path,sys.argv[1:3]);out=ROOT/'outputs/seeker-cm';_,Budget=references(ref);plan=json.loads((out/'connected-mechanisms-plan.json').read_text());ledger=json.loads((out/'.benchmark-output.json').read_text())
 if ledger['total_limit']!=plan['ceiling_bytes']:raise ValueError('Wait for retained ceiling')
 budget=Budget(out,'radar-ground-lowering',limits={'summary':1000000,'diagnostic':25000000,'total':plan['ceiling_bytes']},reason=plan['purpose']);lower=Lower(current_pe(ref,binary));code=lower.source().encode()
 if len(code)>1000000:raise ValueError('Generated source ceiling')
 if not budget.write(out/'radar-ground-lowered.cpp',lambda f:f.write(code),kind='diagnostic'):raise ValueError('Lowering evidence not retained')
 report={'status':'generated_not_validated','original_code_sha256':lower.hashes,'instruction_counts':lower.counts,'child_calls':sorted(lower.calls),'required_dynamic_ranges':lower.globals,'constant_ranges':len(lower.constants),'merged_constant_spans':[{'address':hex(a),'bytes':len(d),'sha256':hashlib.sha256(d).hexdigest()} for a,d in lower.constant_spans],'source_bytes':len(code),'source_sha256':hashlib.sha256(code).hexdigest(),'generator_sha256':sha(Path(__file__)),'runtime_sha256':sha(ROOT/'fm-port/seeker-cm/radar_observation_machine.h'),'scope':'Complete straight-line/labelled current sampled ground and point-response instruction lowering; profiling callbacks are explicit unsupported services; actual runtime globals/reflectivity tables required; no validation or performance acceptance yet.'}
 budget.json(out/'radar-ground-lowering.json',report);print(json.dumps(report));return budget.finish()
if __name__=='__main__':raise SystemExit(main())
