import random,struct,sys
from pathlib import Path
from radar_support_validate import validate
from radar_observation_source_oracle import RadarSourceOracle
def corpus():
 rng=random.Random(0x26106914413de20)
 for n in range(256):
  f=bytearray(1088)
  for at in (0,0x50):struct.pack_into('<13f',f,at,.9,20.,.01,1.,.4,2.,.95,10.,.02,1.,.3,3.,1.)
  struct.pack_into('<2f',f,0x34,1.e10,1.7);f[0x3c]=(n//4)%2;struct.pack_into('<2f',f,0x84,1.e4,1.e-9)
  for j in range(32):struct.pack_into('<f',f,0x8c+4*j,1. if j%2 else .8)
  f[0x110]=(n//8)%2;struct.pack_into('<4f',f,0x114,100.,1000.,.5,.0001);struct.pack_into('<3I',f,0x124,1+n%2,0x800,n%6);f[0x130]=(n//16)%2;struct.pack_into('<4f',f,0x13c,0.,.5,60.,0.)
  for axis in range(2):
   at=336+axis*36;f[at]=(n//32)%2;struct.pack_into('<8f',f,at+4,0. if axis==0 else -5000.,50000. if axis==0 else 10000.,50000. if axis==0 else 5000.,2.,40000. if axis==0 else 9000.,45000. if axis==0 else 9500.,.2,.01)
  f[408]=(n//64)%2;f[409]=(n//128)%2;struct.pack_into('<5f',f,412,0.,50. if n%3 else 0.,.1,0.,0.)
  for index in range(4):
   frame=[1.,0.,0.,0.,1.,0.,0.,0.,1.,(100. if index>=2 and n%2 else 0.),1000.,0.,200.+index*5,2.,-3.,0.];struct.pack_into('<16f',f,444+index*64,*frame)
  struct.pack_into('<2f',f,700,1.,2.);struct.pack_into('<i4If',f,708,-1,n%2,(n//2)%2,(n//4)%2,(n//8)%2,0. if n%19==0 else 1.)
  for at,time in ((732,2.),(772,1.)):
   position=[(500.,1000.,5000.,12000.)[n%4],1000.+rng.uniform(-20.,20.),rng.uniform(-10.,10.)];quat=[0.,0.,0.,1.] if n%3 else [0.,.6,0.,.8];velocity=[-200.,3.,5.];struct.pack_into('<10f',f,at,*position,*quat,*velocity)
  struct.pack_into('<6f',f,812,-3.,-1.,-2.,5.,2.,3.);struct.pack_into('<6f',f,836,-3.,-1.,-2.,5.,2.,3.);struct.pack_into('<fIf',f,860,0.,1 if n>=224 else 0,1002. if n%2 else 1000.)
  struct.pack_into('<11f',f,872,.5,1.,1.,.5,2.,1.,-1.,-1.,-1.,-1.,-1.);count=1+n%4;struct.pack_into('<I4I',f,916,count,1,2,3,8)
  struct.pack_into('<13f2I',f,936,1.,1.,0.,0.,0.,0.,0.,0.,2.,3.,4.,10.,5.,0x800,123+n);struct.pack_into('<fI',f,996,(.5,1.,2.)[n%3],1)
  f[1004:1008]=bytes([1,0 if n%17==0 else 1,0x69,0x69]);struct.pack_into('<fI2f',f,1008,(.25,.5,1.)[n%3],(n//64)%2,2.,.1)
  struct.pack_into('<8fI',f,1024,5000.,0.,50000.,0.,0.,10000.,.2,.2,n%2);yield bytes(f)
if __name__=='__main__':
 ref,binary=map(Path,sys.argv[1:3]);raise SystemExit(validate(ref,binary,'radar-source','radar_observation_source_driver.cpp',RadarSourceOracle,corpus,1088,72,350000,['radar_observation_source.h','radar_observation_return.h','tools/radar_observation_source_oracle.py','tools/radar_observation_source_validate.py'],'Complete current per-target numerical return with supplied availability/bounds/pose/terrain/signature virtuals and cached visibility. Includes call/request digest, projected-buffer mutation, water clipping, band order, gates, angle alias and attenuation. Real source and ray producer equivalence remain separate.'))
