import random,struct,sys
from pathlib import Path
from radar_support_validate import validate
from radar_observation_ground_oracle import RadarGroundOracle
def corpus():
 rng=random.Random(0x261069144144420)
 for n in range(256):
  f=bytearray(668);f[0x3c]=1 if n<224 else n%3
  for at in [0x10,0x28,0x60,0x78]:struct.pack_into('<f',f,at,rng.choice([.01,.05,.1,.3]))
  for at in [8,0x20,0x58,0x70]:struct.pack_into('<f',f,at,rng.choice([0.,.001,.01,.1]))
  struct.pack_into('<f',f,0x134,2.)
  for index in range(4):
   values=[rng.choice([0.,.5,1.]),rng.uniform(-.9,.9),rng.uniform(-.5,.5),0.,1.,0.,0.,0.,1.,0.,rng.choice([-1.,0.,5.,10.,100.,1000.,10000.]),0.,100.,-2.,10.,rng.choice([0.,20.])];struct.pack_into('<16f',f,336+64*index,*values)
  struct.pack_into('<2f',f,592,9.,10.);struct.pack_into('<16f',f,600,*[100.+j for j in range(16)]);struct.pack_into('<I',f,664,n%2);yield bytes(f)
if __name__=='__main__':
 ref,binary=map(Path,sys.argv[1:3]);raise SystemExit(validate(ref,binary,'radar-ground-setup','radar_observation_ground_driver.cpp',RadarGroundOracle,corpus,668,68,200000,['radar_observation_ground.h','radar_support_trig.h','tools/radar_observation_ground_oracle.py','tools/radar_observation_ground_validate.py'],'Complete current analytical-ground setup144144420 with original atan2/sinf, explicit old/new transmitter frames, height clamps and current-game horizon constants. Does not certify analytical return or sampled quadrature.'))
