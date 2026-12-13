import random,struct,sys
from pathlib import Path
from radar_support_emitter_oracle import RadarEmitterOracle
from radar_support_validate import validate
def corpus():
 rng=random.Random(0x261069145523700)
 for n in range(512):
  f=bytearray(1168);struct.pack_into('<I',f,0,1 if n<448 else 2);f[4]=0 if n<448 else (n//2)%2;struct.pack_into('<I',f,16,2)
  for channel in range(2):
   at=20+448*channel;f[at+64]=1 if n<448 else n%2;struct.pack_into('<3f',f,at+4,rng.choice([-.9,0.,.5,.9]),rng.choice([.1,1.,10.,100.]),rng.choice([0.,.01,.1]));struct.pack_into('<2f',f,at+56,2.,10.);struct.pack_into('<I',f,at+300,0x800)
  struct.pack_into('<2f',f,1032,rng.uniform(-1.5,1.5),rng.uniform(-1.5,1.5));struct.pack_into('<I',f,1096,n%2)
  struct.pack_into('<3f',f,1120,*[rng.uniform(-1.,1.) for _ in range(3)]);struct.pack_into('<7I',f,1132,n%6,123+n,2 if n<448 else (n//4)%4,0x800 if n<448 else 0x400,0x800,0x1000,(n//8)%3);struct.pack_into('<I',f,1160,(n//16)%2);yield bytes(f)
class Oracle(RadarEmitterOracle):
 def evaluate(self,f):return self.evaluate_emitter(f)
if __name__=='__main__':
 ref,binary=map(Path,sys.argv[1:3]);raise SystemExit(validate(ref,binary,'radar-emitter','radar_support_emitter_driver.cpp',Oracle,corpus,1168,68,700000,['radar_support_emitter.h','tools/radar_support_emitter_oracle.py','tools/radar_support_emitter_validate.py'],'Current complete radar-guidance emitter and virtual signature, phases0..5, family/mask/semi-active gates, antenna exponential both CPU dispatches and original output metadata.'))
