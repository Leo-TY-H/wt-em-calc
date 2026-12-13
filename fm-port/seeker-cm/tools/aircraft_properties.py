"""Current aircraft sensor globals and per-aircraft coefficients, original code.

The startup slices execute the original temperature-curve builder and loaded
defaults. Scene-varying atmosphere and signature observers remain live inputs.
"""
import argparse,gzip,hashlib,json,re,struct,sys
from pathlib import Path
import capstone as cs
from unicorn import x86_const as x
from common import ROOT,references,sha,BUILD,BINARY_SHA256
from radar_properties_common import RadarCommonOracle
RANGES={0x140e97b8b:0x140e9896a,0x140eafac3:0x140eafb26,
        0x140e9c9f9:0x140e9ca75,0x140dad74b:0x140dad8c8}
class AircraftPropertiesOracle(RadarCommonOracle):
 def __init__(self,repo,binary):
  super().__init__(repo,binary);md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for a,e in RANGES.items():
   code=self.pe.read(a,e-a);self.map(a,code);self.hashes[hex(a)]=hashlib.sha256(code).hexdigest()
   for ins in md.disasm(code,a):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      at=ins.address+ins.size+op.mem.disp;self.map(at,self.pe.read(at,256) if self.pe.offset(at) is not None else bytes(256))
  # Restore the already supplied allocator after mapping all BSS references.
  self.map(0x148036118,struct.pack('<Q',self.base+0x21000))
 def guard(self,m,address,size,_):
  if any(a<=address<e for a,e in RANGES.items()):return
  return super().guard(m,address,size,_)
 def service(self,m,address,size,_):
  if address not in (0x1431d6bb0,0x1431d77e0):return super().service(m,address,size,_)
  a,b,c,d=[m.reg_read(r) for r in (x.UC_X86_REG_RCX,x.UC_X86_REG_RDX,x.UC_X86_REG_R8,x.UC_X86_REG_R9)]
  fmt=self.string(a if address==0x1431d6bb0 else c);args=b if address==0x1431d6bb0 else d
  if not re.fullmatch(r'(airframeInfraRedTemperatureRatioToBrightnessMult|aircraftRadarCrossSectionParams|vehicleRadarCrossSectionParams|weaponCrossSectionParams)%[di]',fmt):return super().service(m,address,size,_)
  kind,value=struct.unpack('<I4xQ',m.mem_read(args,16))
  if kind!=3:raise ValueError('Aircraft formatted-key type')
  data=(fmt%value).encode()
  if address==0x1431d77e0:m.mem_write(a,data+b'\0')
  sp=m.reg_read(x.UC_X86_REG_RSP);m.reg_write(x.UC_X86_REG_RAX,len(data));m.reg_write(x.UC_X86_REG_RIP,struct.unpack('<Q',m.mem_read(sp,8))[0]);m.reg_write(x.UC_X86_REG_RSP,sp+8)
 def reset(self,dispatch):
  self.cursor=self.base+0x24000;self.names={};self.blocks={0x148038c38:{}};self.block_parameters={0x148038c38:[]};self.parameters=[];self.reads=[];self.dispatch=dispatch;self.shared=self.alloc(128)
 def run_slice(self,start,end,regs):
  self.map(0x147b672f8,bytes(4));sp=self.sp-8;self.m.mem_write(sp,bytes(0x300))
  for reg,value in ((x.UC_X86_REG_RSP,sp),(x.UC_X86_REG_MXCSR,0x1f80),*regs):self.m.reg_write(reg,value)
  self.m.emu_start(start,end,count=3000000)
  if self.m.reg_read(x.UC_X86_REG_RIP)!=end:raise ValueError('Aircraft loader slice instruction budget')
 def load_globals(self,gameplay,dispatch):
  self.reset(dispatch)
  # Only the actual scalar/curve subtree consumed here. Unrelated nested
  # radar/laser settings do not need duplicate decoded allocations.
  sensors={k:v for k,v in gameplay['sensorsConstants'].items() if not isinstance(v,dict)}
  sensor_block=self.block(sensors);fm_block=self.block({k:gameplay['fmConstants'][k] for k in ('horsePowersToInfraRedBrightness','thrustKgsToInfraRedBrightness','afterburnerThrustKgsToInfraRedBrightness') if k in gameplay['fmConstants']})
  self.write(self.shared+0x20,'<I',len(self.names));self.map(0x14805f060,bytes(0x108))
  # Exact file initializer. This constant is the reference temperature used at
  # load time, distinct from mission-varying actual sea temperature147b23cf8.
  self.map(0x147b23ce8,self.pe.read(0x147b23ce8,4))
  sp=self.sp-8
  # 140e97b9a sets RSI itself. RDI is restored from parent stack+68 only for
  # laser reflection getters; a decoded gameplay root is supplied there.
  root=self.block({k:gameplay[k] for k in ('irUnitReflectionCoeff','laserReflectionCoeff') if k in gameplay})
  self.write(self.shared+0x20,'<I',len(self.names))
  self.run_slice(0x140e97b8b,0x140e983a0,((x.UC_X86_REG_R12,sensor_block),(x.UC_X86_REG_XMM8,0x3f800000)))
  # Skip the unrelated laser-reflection getter slice, not signature math.
  # Entry983de assigns the RCS defaults before all relevant getter calls.
  self.run_slice(0x140e983de,0x140e9896a,((x.UC_X86_REG_R12,sensor_block),))
  self.run_slice(0x140e9c9f9,0x140e9ca75,((x.UC_X86_REG_RSI,fm_block),))
  ptr,count,capacity=struct.unpack('<QII',self.m.mem_read(0x14805f0b8,16))
  if count>128:raise ValueError('Retained temperature curve capacity')
  curve=bytes(self.m.mem_read(ptr,count*12)) if count else b''
  image=bytearray(self.m.mem_read(0x14805f060,0x108));struct.pack_into('<Q',image,0x58,0x400000)
  return bytes(image),curve,bytes(self.m.mem_read(0x147b29640,12))
 def load_aspect(self,config):
  # R14 is the source block; R12 is the unit property object in140daafc0.
  self.reset(0);block=self.block(config);self.write(self.shared+0x20,'<I',len(self.names));props=self.base+0x1000
  self.m.mem_write(props+0x550,b'\xa5'*44)
  self.run_slice(0x140dad74b,0x140dad8c8,((x.UC_X86_REG_R14,block),(x.UC_X86_REG_R12,props)))
  return bytes(self.m.mem_read(props+0x550,44))
def main():
 ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('reference',type=Path);ap.add_argument('binary',type=Path);ap.add_argument('--pilot',action='store_true');args=ap.parse_args();ref,binary=args.reference,args.binary;out=ROOT/'outputs/seeker-cm';_,Budget=references(ref);prefix='aircraft-properties-pilot' if args.pilot else 'aircraft-properties';budget=Budget(out,'current-'+prefix)
 assets=json.loads((out/'installed-assets.json').read_text());entries=assets['assets']
 def read(key):
  entry=entries[key];raw=gzip.decompress((out/entry['path']).read_bytes())
  if hashlib.sha256(raw).hexdigest()!=entry['sha256']:raise ValueError('Asset identity '+key)
  return json.loads(raw)
 gameplay=read('config/gameplay.blk');oracle=AircraftPropertiesOracle(ref,binary);packets=bytearray();rows=[]
 try:
  for dispatch in (0,1):
   image,curve,fm=oracle.load_globals(gameplay,dispatch);regions=[]
   for address,data in [(0x14805f060,image),(0x400000,curve),(0x147b29640,fm)]:
    regions.append({'address':hex(address),'offset':len(packets),'bytes':len(data),'sha256':hashlib.sha256(data).hexdigest()});packets.extend(data)
   rows.append({'dispatch':dispatch,'regions':regions,'keys':sorted(set(oracle.reads))})
  aircraft=[];fleet=json.loads((out/'fm-input-audit.json').read_text())['units']
  keys={'airframeInfraRedBrightnessMult','engineInfraRedBrightnessAspectMultFront','engineInfraRedBrightnessAspectMultSide','engineInfraRedBrightnessAspectMultRear','radarCrossSectionAspectMultFront','radarCrossSectionAspectMultSide','radarCrossSectionAspectMultRear','propellerCrossSectionMult'}
  for unit in (fleet[:1] if args.pilot else fleet):
   asset='gamedata/flightmodels/'+unit['id']+'.blk';doc=read(asset)
   config={k:v for k,v in doc.items() if k in keys};data=oracle.load_aspect(config)
   aircraft.append({'id':unit['id'],'asset':asset,'sha256':entries[asset]['sha256'],'offset':len(packets),'bytes':len(data),'keys':sorted(config)});packets.extend(data)
 finally:oracle.math.close()
 if len(packets)>100000:raise ValueError('Aircraft property packet ceiling')
 if not budget.write(out/(prefix+'.bin'),lambda f:f.write(packets),kind='diagnostic'):raise ValueError('Required packet missing')
 report={'status':'original_loader_output','binary_build':BUILD,'binary_sha256':BINARY_SHA256,'resource_version':assets['resource_version'],'gameplay_sha256':entries['config/gameplay.blk']['sha256'],'globals':rows,'aircraft':aircraft,'packet_sha256':hashlib.sha256(packets).hexdigest(),'packet_bytes':len(packets),'pilot':args.pilot,'projected_aircraft_bytes':44*len(fleet),'original_code_sha256':oracle.hashes,
  'scope':'Original scalar/curve signature startup slices and first11 unit coefficients. Native family6 sonar coefficient, targetSignature overrides, mission atmosphere and runtime unit multipliers remain separate. Unwritten bytes in the global image are not initialized live defaults.',
  'live_in_provenance':{'R12':'sensorsConstants block resolved by parent140e90f00','XMM8':'float1 assigned140e93a9a','base_temperature':'file initializer147b23ce8, current actual atmosphere is separate','R14/R12_unit':'source block/destination property object140daafc0'},
  'sources':{str(p.relative_to(ROOT)):sha(p) for p in (Path(__file__),Path(__file__).with_name('radar_properties_common.py'),Path(__file__).with_name('radar_properties_oracle.py'))}}
 budget.json(out/(prefix+'.json'),report);print(json.dumps({'status':report['status'],'aircraft':len(aircraft),'packet_bytes':len(packets)}));return budget.finish()
if __name__=='__main__':raise SystemExit(main())
