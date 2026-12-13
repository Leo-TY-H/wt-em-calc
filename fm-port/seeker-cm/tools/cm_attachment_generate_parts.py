"""Emit bounded scalar helpers for current attachment getter matrix branches."""
import copy,hashlib,sys
from pathlib import Path
import capstone as cs
from common import ROOT,current_pe
class Scalars:
 def __init__(self,inputs):self.inputs=inputs;self.reg={};self.stack={};self.outputs={};self.lines=[];self.serial=0
 def read(self,op,ins,lane=0):
  if op.type==cs.x86.X86_OP_REG:return self.reg[ins.reg_name(op.reg)][lane]
  if op.type!=cs.x86.X86_OP_MEM:raise ValueError('Unsupported source')
  base=ins.reg_name(op.mem.base);offset=op.mem.disp+lane*4
  if base=='rsp':return self.stack[offset]
  return self.inputs(base,ins.reg_name(op.mem.index) if op.mem.index else '',offset)
 def write(self,op,value,ins,lane=0):
  if op.type==cs.x86.X86_OP_REG:
   name=ins.reg_name(op.reg);self.reg.setdefault(name,[None]*4)[lane]=value;return
  if op.type!=cs.x86.X86_OP_MEM or op.mem.index:raise ValueError('Unsupported destination')
  base=ins.reg_name(op.mem.base);offset=op.mem.disp+lane*4
  if base=='rsp':self.stack[offset]=value
  elif base=='rsi':self.outputs[offset//4]=value
  else:raise ValueError('Unknown output pointer '+base)
 def execute(self,ins):
  op=ins.mnemonic;args=ins.operands
  if op=='movss':self.write(args[0],self.read(args[1],ins),ins)
  elif op in ('movaps','movups'):
   values=[self.read(args[1],ins,j) for j in range(4)]
   for j,v in enumerate(values):self.write(args[0],v,ins,j)
  elif op=='movshdup':
   values=[self.read(args[1],ins,j) for j in (1,1,3,3)]
   for j,v in enumerate(values):self.write(args[0],v,ins,j)
  elif op in ('addss','subss','mulss'):
   a=self.read(args[0],ins);b=self.read(args[1],ins)
   if a is None or b is None:raise ValueError('Undefined scalar at '+hex(ins.address))
   if 'unresolved_' in a or 'unresolved_' in b:raise ValueError('Core interface misses native live scalar at '+hex(ins.address))
   name='v'+str(self.serial);self.serial+=1;symbol={'addss':'+','subss':'-','mulss':'*'}[op]
   self.lines.append('    const float '+name+' = '+a+' '+symbol+' '+b+'; // '+format(ins.address,'x'))
   self.write(args[0],name,ins)
  elif op=='nop':pass
  else:raise ValueError('Unsupported numeric opcode '+op+' at '+hex(ins.address))
 def run(self,pe,start,end):
  md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for ins in md.disasm(pe.read(start,end-start),start):self.execute(ins)
 def output(self,indent='    '):
  if set(self.outputs)!=set(range(12)):raise ValueError('Incomplete Mat34')
  return [indent+'const float result[12]={'+','.join(self.outputs[j] for j in range(12))+'};',indent+'__builtin_memcpy(output,result,48);']
def generate(pe):
 def hook_input(base,index,offset):
  if index:raise ValueError('Unexpected hook index')
  if base=='rax' and 0<=offset<64:return f'hook[{offset//4}]'
  if base=='rbx' and 0<=offset<48:return f'caller[{offset//4}]'
  raise ValueError('Unknown hook input')
 hook=Scalars(hook_input);hook.run(pe,0x1414490b0,0x141449304)
 def main_input(base,index,offset):
  if base=='rbx' and not index and 0<=offset<48:return f'caller[{offset//4}]'
  if base=='rdi' and not index and 0x1b8<=offset<0x1e8:return f'mount[{(offset-0x1b8)//4}]'
  if base=='rdi' and not index and 0x188<=offset<0x1b8:return f'emitter[{(offset-0x188)//4}]'
  if base=='rax' and index=='rcx' and 0<=offset<48:return f'emitter[{offset//4}]'
  raise ValueError('Unknown main input '+base+' '+index+' '+hex(offset))
 main=Scalars(main_input)
 for j in range(12):main.stack[0x80+j*4]=f'basis[{j}]'
 main.run(pe,0x14144931c,0x1414497df);prefix=list(main.lines)
 plain=copy.deepcopy(main);plain.lines=[];plain.run(pe,0x1414498df,0x141449900);plain.run(pe,0x141449d71,0x141449dc3)
 selected=copy.deepcopy(main);selected.lines=[]
 # Two spills are made before the index/interface branches; those branches
 # only choose the relative emitter pointer for this numerical helper.
 selected.stack[0x28]=selected.reg['xmm3'][0];selected.stack[0x34]=selected.reg['xmm7'][0]
 resolved={value:f'core[{j}]' for j,value in plain.outputs.items()}
 def remap(value):
  if value in resolved:return resolved[value]
  return ('unresolved_'+value) if value is not None else None
 selected.reg={name:[remap(v) for v in values] for name,values in selected.reg.items()}
 selected.stack={offset:remap(value) for offset,value in selected.stack.items()};selected.serial=0
 default=copy.deepcopy(selected);default.run(pe,0x141449905,0x141449acb);default.run(pe,0x141449c8f,0x141449dc3)
 selected.run(pe,0x141449ae2,0x141449dc3)
 hashes={hex(a):hashlib.sha256(pe.read(a,e-a)).hexdigest() for a,e in ((0x1414490b0,0x141449304),(0x14144931c,0x1414497df),(0x141449905,0x141449acb),(0x141449ae2,0x141449dc3))}
 lines=['#pragma once','// Generated from current 141448ff0 scalar instructions. Do not reassociate.',
  '// '+str(hashes),'namespace wt_sensor {',
  'inline void cm_attachment_hook(const float* hook,const float* caller,float* output){',*hook.lines,*hook.output(),'}',
  'inline void cm_attachment_core(const float* basis,const float* caller,const float* mount,float* output){',*prefix,*plain.lines,*plain.output(),'}',
  'inline void cm_attachment_emitter(const float* core,const float* emitter,bool default_path,float* output){',
  '    if(default_path){',*default.lines,*default.output('        '),'        return;','    }',*selected.lines,*selected.output(),'}','}','']
 text='\n'.join(lines)
 if len(text.encode())>50000:raise ValueError('Generated attachment source ceiling')
 return text
if __name__=='__main__':
 pe=current_pe(Path(sys.argv[1]),Path(sys.argv[2]));target=ROOT/'fm-port/seeker-cm/cm_attachment_composition.h'
 if target.exists() and '--replace-owned-source' not in sys.argv:raise ValueError('Existing source requires reviewed regeneration')
 target.write_text(generate(pe),encoding='utf-8',newline='\n');print({'source':str(target),'bytes':target.stat().st_size})
