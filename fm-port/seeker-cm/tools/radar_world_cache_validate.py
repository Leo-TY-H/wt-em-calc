import random,struct,sys
from pathlib import Path
from radar_support_validate import validate
from radar_world_cache_oracle import RadarCacheOracle
def corpus():
 rng=random.Random(0x26106914413ffb0)
 for n in range(384):
  f=bytearray(512);struct.pack_into('<4f',f,0,.1,1.,4.,.99);count=n%8;source=(n//8)%3;target=1000+(n//24)%10
  struct.pack_into('<6I',f,16,count,1 if n<320 else n%2,1 if n<320 else (n//2)%2,1 if n<320 else (n//4)%2,source,target);struct.pack_into('<7f',f,40,rng.choice([-.1,0.,.05,.1,.99,1.,2.]),rng.choice([0.,1.,2.,3.]),0.,0.,rng.choice([.98,.99,1.]),0.,0.)
  struct.pack_into('<6I',f,68,n%3,0x12345678+n,0x76543210-n,2,0x11111111,0x22222222)
  for j in range(8):
   struct.pack_into('<Q7f4B2I',f,96+j*48,(source<<32)|(1000+j),(-1.,0.,.5)[(n+j)%3],1.,0.,0.,0.,0.,0.,j%3,0x69,0x69,0x69,0xabcdef00+j,0xfedcba00+j)
  struct.pack_into('<2f',f,480,10000.,-1.);yield bytes(f)
if __name__=='__main__':
 ref,binary=map(Path,sys.argv[1:3]);raise SystemExit(validate(ref,binary,'radar-cache','radar_world_cache_driver.cpp',RadarCacheOracle,corpus,512,408,400000,['radar_world_cache.h','tools/radar_world_cache_oracle.py','tools/radar_world_cache_validate.py'],'Current complete trace-cache lookup/refresh/replay, sorted insertion and inline-to-heap transition, with supplied ray results; no collision producer equivalence claim.'))
