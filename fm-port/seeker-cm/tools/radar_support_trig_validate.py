import random,struct,sys
from pathlib import Path
from common import current_pe
from native_power_windows import NativePower
from radar_support_validate import validate
class Oracle:
 def __init__(self,ref,binary):self.native_math=NativePower(current_pe(ref,binary));self.hashes=self.native_math.scalar_hashes
 def evaluate(self,f):
  kind,dispatch,value=struct.unpack_from('<IIf',f);result=self.native_math.scalar('cos' if kind else 'sin',value,dispatch);return struct.pack('<fI',result,0)
def corpus():
 rng=random.Random(0x261069146c70360);points=[0.,-0.,1.e-30,-1.e-30,.0001220703125,.0078125,.7853981852531433,1.5707963705062866,3.1415927410125732,6.2831854820251465,8.]
 for kind in (0,1):
  for dispatch in (0,1):
   for point in points:
    yield struct.pack('<IIfI',kind,dispatch,point,0)
    if point:
     bits=struct.unpack('<I',struct.pack('<f',abs(point)))[0]
     for delta in (-2,-1,0,1,2):
      value=struct.unpack('<f',struct.pack('<I',bits+delta))[0]
      if value<=8:
       for sign in (-1,1):yield struct.pack('<IIfI',kind,dispatch,value*sign,0)
   for _ in range(512):yield struct.pack('<IIfI',kind,dispatch,rng.uniform(-8.,8.),0)
if __name__=='__main__':
 ref,binary=map(Path,sys.argv[1:3]);raise SystemExit(validate(ref,binary,'radar-trig','radar_support_trig_driver.cpp',Oracle,corpus,16,8,100000,['radar_support_trig.h','tools/radar_support_trig_validate.py'],'Current original scalar sinf/cosf ordinary |angle|<=8, both SSE and AVX/FMA arithmetic and reduction, tiny values and next-float boundaries. No host transcendental oracle.'))
