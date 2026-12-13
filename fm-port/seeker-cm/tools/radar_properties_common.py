"""Execute current legacy radar globals slice then radarCommon overrides.

The legacy slice's live-ins are explicitly taken from the current function's
preceding assignments, not from a historical executable or a zero guess.
"""
import gzip,hashlib,json,re,struct,sys
from pathlib import Path
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from common import ROOT,references,sha,BUILD,BINARY_SHA256
from radar_properties_oracle import RadarPropertiesOracle
RANGES={0x144147740:0x1441478d0,0x140e9899b:0x140e99490,0x144138b20:0x144139914,0x144139920:0x144139ae0}
EXTRA={0x140258ed0,0x22001f218}
class RadarCommonOracle(RadarPropertiesOracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary);md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a,e in RANGES.items():
   code=self.pe.read(a,e-a);self.map(a,code);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest()
   for ins in md.disasm(code,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      at=ins.address+ins.size+op.mem.disp;self.map(at,self.pe.read(at,256) if self.pe.offset(at) is not None else bytes(256))
  for a in EXTRA:self.map(a,b'\xc3');self.m.hook_add(uc.UC_HOOK_CODE,self.service,begin=a,end=a)
  self.map(0x148036118,struct.pack('<Q',self.base+0x21000));self.write(self.base+0x21118,'<Q',0x22001f218)
 def guard(self,m,address,size,_):
  if address in EXTRA or any(a<=address<e for a,e in RANGES.items()):return
  return super().guard(m,address,size,_)
 def block(self,config,name=''):
  p=super().block(config,name);descriptor=struct.unpack('<Q',self.m.mem_read(p+24,8))[0];array=struct.unpack('<Q',self.m.mem_read(descriptor,8))[0]
  for j,(key,value) in enumerate(self.block_parameters[p]):
   if isinstance(value,list) and len(value)==2:self.m.mem_write(array+8*j+3,b'\x04') #140e99084..91,144139248 vector2 tag
  return p
 def service(self,m,address,size,_):
  a,b,c,d=[m.reg_read(r) for r in (x.UC_X86_REG_RCX,x.UC_X86_REG_RDX,x.UC_X86_REG_R8,x.UC_X86_REG_R9)];answer=0
  if address==0x22001f218:answer=self.alloc(b)
  elif address==0x140258ed0:
   if b>128:raise ValueError('Bounded ground curve capacity')
   old,count=struct.unpack('<QI',m.mem_read(a,12));new=self.alloc(max(12,b*12))
   if count:m.mem_write(new,bytes(m.mem_read(old,count*12)))
   self.write(a,'<Q',new);self.write(a+12,'<I',b)
  elif address in (0x1431d6bb0,0x1431d77e0):
   fmt=self.string(a if address==0x1431d6bb0 else c);args=b if address==0x1431d6bb0 else d
   if not re.fullmatch(r'(radarFrequencyBandCrossSection|radarFrequencyBandsProperties|frequencyBandsProperties|band|backScattering)%[di]',fmt):return super().service(m,address,size,_)
   kind,value=struct.unpack('<I4xQ',m.mem_read(args,16))
   if kind!=3:raise ValueError('Radar global formatted-key type')
   text=(fmt%value).encode();answer=len(text)
   if address==0x1431d77e0:m.mem_write(a,text+b'\0')
  else:return super().service(m,address,size,_)
  sp=m.reg_read(x.UC_X86_REG_RSP);m.reg_write(x.UC_X86_REG_RAX,answer);m.reg_write(x.UC_X86_REG_RIP,struct.unpack('<Q',m.mem_read(sp,8))[0]);m.reg_write(x.UC_X86_REG_RSP,sp+8)
 def load_common(self,sensors,common,dispatch):
  self.cursor=self.base+0x24000;self.names={};self.blocks={0x148038c38:{}};self.block_parameters={0x148038c38:[]};self.parameters=[];self.reads=[];self.dispatch=dispatch;self.shared=self.alloc(128)
  selected={k:v for k,v in sensors.items() if k.startswith(('radarFrequencyBandCrossSection','radarFrequencyBandsProperties','bistaticRadar')) or k=='monostaticRadarBackScatteringMult'}
  block=self.block(selected);overrides=self.block(common);self.write(self.shared+0x20,'<I',len(self.names));self.map(0x14808d900,bytes(0x160));self.map(0x147b672f8,bytes(4));sp=self.sp-8;self.m.mem_write(sp,bytes(0x300))
  self.write(sp+0x90,'<Q',block) #140e97ea6 savesR12;140e98a04 reloads it between band classes.
  #Current static initializer is a leaf absent from unwind-based xrefs. Stop
  #before its atexit registration; all numerical writes are complete at78c4.
  self.m.reg_write(x.UC_X86_REG_RSP,sp);self.m.reg_write(x.UC_X86_REG_MXCSR,0x1f80);self.m.emu_start(0x144147740,0x1441478c4,count=1000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=0x1441478c4:raise ValueError('Radar common static initializer budget')
  # The containing loader's preserved live-ins: R14 at140e988b8; XMM9 at
  #140e91edc, XMM8 at140e93a9a, XMM10 at140e97e9d.
  for reg,v in ((x.UC_X86_REG_RSP,sp),(x.UC_X86_REG_R12,block),(x.UC_X86_REG_R14,sp+0x30),(x.UC_X86_REG_XMM8,0x3f800000),(x.UC_X86_REG_XMM9,struct.unpack('<I',self.pe.read(0x1472aaed8,4))[0]),(x.UC_X86_REG_XMM10,struct.unpack('<I',self.pe.read(0x1472a9270,4))[0]),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(reg,v)
  self.m.emu_start(0x140e9899b,0x140e99490,count=3000000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=0x140e99490:raise ValueError('Legacy radar globals slice instruction budget')
  self.m.mem_write(self.sp,bytes(0x100));self.write(self.sp,'<Q',self.stop)
  for reg,v in ((x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_RCX,overrides),(x.UC_X86_REG_MXCSR,0x1f80)):self.m.reg_write(reg,v)
  self.m.emu_start(0x144138b20,self.stop,count=3000000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop:raise ValueError('Radar common overrides instruction budget')
  image=bytearray(self.m.mem_read(0x14808d900,0x160));curves=[]
  for j in range(5):
   ptr,count,capacity=struct.unpack_from('<QII',image,0x20+j*32)
   if count>128:raise ValueError('Current ground curve bound')
   data=bytes(self.m.mem_read(ptr,count*12)) if count else b'';canonical=0x400000+j*0x1000;struct.pack_into('<Q',image,0x20+j*32,canonical);curves.append((canonical,data))
  return bytes(image),curves
def main():
 ref,binary=map(Path,sys.argv[1:3]);out=ROOT/'outputs/seeker-cm';_,Budget=references(ref);plan=json.loads((out/'connected-mechanisms-plan.json').read_text());ledger=json.loads((out/'.benchmark-output.json').read_text())
 if ledger['total_limit']!=plan['ceiling_bytes']:raise ValueError('Wait for retained ceiling')
 budget=Budget(out,'current-radar-common',limits={'summary':1000000,'diagnostic':25000000,'total':plan['ceiling_bytes']},reason=plan['purpose']);assets=json.loads((out/'installed-assets.json').read_text());entry=assets['assets']['config/gameplay.blk'];raw=gzip.decompress((out/entry['path']).read_bytes())
 if hashlib.sha256(raw).hexdigest()!=entry['sha256']:raise ValueError('Gameplay identity')
 gameplay=json.loads(raw);oracle=RadarCommonOracle(ref,binary);packets=bytearray();rows=[];failures=[];history=[];report_path=out/'radar-common-globals.json'
 if report_path.exists():
  old=json.loads(report_path.read_text());history=old.get('failure_history',[])+old.get('failures',[])
 try:
  for dispatch in (0,1):
   try:
    image,curves=oracle.load_common(gameplay['sensorsConstants'],gameplay['radarCommon'],dispatch);regions=[]
    for address,data in [(0x14808d900,image),*curves]:regions.append({'address':hex(address),'offset':len(packets),'bytes':len(data),'sha256':hashlib.sha256(data).hexdigest()});packets.extend(data)
    rows.append({'dispatch':dispatch,'regions':regions,'lookup_keys':sorted(set(oracle.reads))})
   except Exception as exc:failures.append({'dispatch':dispatch,'cause':type(exc).__name__+': '+str(exc)[:600],'rip':hex(oracle.m.reg_read(x.UC_X86_REG_RIP))})
 finally:oracle.math.close()
 if len(packets)>100000:raise ValueError('Radar common retained profile ceiling')
 if not budget.write(out/'radar-common-globals.bin',lambda f:f.write(packets),kind='diagnostic'):raise ValueError('Common profile evidence not retained')
 report={'status':'original_loader_output','binary_build':BUILD,'binary_sha256':BINARY_SHA256,'resource_version':assets['resource_version'],'gameplay_sha256':entry['sha256'],'rows':rows,'original_code_sha256':oracle.hashes,'scalar_math_sha256':oracle.math.scalar_hashes,'packet_sha256':hashlib.sha256(packets).hexdigest(),'packet_bytes':len(packets),'live_in_provenance':{'R12':'decoded sensorsConstants block already resolved by parent140e90f00','R14':'140e988b8 = RSP+30','XMM8':'140e93a9a = float1 at146c7caa4','XMM9':'140e91edc = radians multiplier1472aaed8','XMM10':'140e97e9d = epsilon1472a9270'},'scope':'Native legacy five radar band classes/reflectivity curves/attenuation and monostatic/bistatic parameters, then current radarCommon override loader. Global records not initialized by this slice or authored overrides retain standalone fresh-BSS values and are UNVERIFIED as live defaults; do not promote them implicitly. Profiling fields are not game-model inputs.','sources':{str(p.relative_to(ROOT)):sha(p) for p in (Path(__file__),Path(__file__).with_name('radar_properties_oracle.py'))}}
 report['failures']=failures;report['failure_history']=history
 report['live_in_provenance']['stack90']='140e97ea6 savesR12;140e98a04 reloads betweenclasses'
 report['initialization']='Original leaf144147740..1441478c4 executes all static numerical writes before legacy andoverride loaders.1441478bb writesword0100 at14808da4c; useTraceCache defaultsTRUE. Trailing atexit registration is not a numerical producer.'
 report['failure_history'].append({'phase':'initialization coverage','cause':'Earlier commonpacket ran from freshBSS and explicitly marked unwritten defaults UNVERIFIED. Rawleaf scan found static initializer144147740, omitted byunwind-only lookup.','resolution':'Execute original static writes beforelegacy+override loading; no fitted constants or forcedcachepolicy.'})
 report['scope']='Original static common initialization plus native legacy five radar classes/reflectivity curves andcurrent radarCommon overrides. Profiling tags remain nonnumerical runtime services. Trailing initializer atexit registration is outside numerical scope.'
 if failures:report['status']='incomplete'
 budget.json(report_path,report);print(json.dumps({'status':report['status'],'packet_bytes':len(packets),'rows':rows,'failures':failures}));return max(budget.finish(),bool(failures))
if __name__=='__main__':raise SystemExit(main())
