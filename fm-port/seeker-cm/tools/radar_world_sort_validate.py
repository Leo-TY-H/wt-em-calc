import random,struct,sys
from pathlib import Path
from radar_support_validate import validate
from radar_world_sort_oracle import RadarSortOracle
def corpus():
 rng=random.Random(0x26106914415bd80)
 for n in range(128):
  count=[0,1,2,3,15,23,24,25,64,127,128,129,192,255,256,256][n%16];f=bytearray(3088);struct.pack_into('<2I',f,0,count,1 if n>=112 else 0xffffffff)
  for j in range(256):
   pattern=n//16;score=j if pattern==0 else -j if pattern==1 else j%3 if pattern==2 else 0 if pattern==3 else min(j,count-j) if pattern==4 else j%2 if pattern==5 else rng.randrange(32) if pattern==6 else rng.randrange(8)
   struct.pack_into('<3f',f,16+j*12,j+.25,-j-.5,score)
  yield bytes(f)
if __name__=='__main__':
 ref,binary=map(Path,sys.argv[1:3]);raise SystemExit(validate(ref,binary,'radar-sort','radar_world_sort_driver.cpp',RadarSortOracle,corpus,3088,3072,800000,['radar_world_sort.h','tools/radar_world_sort_oracle.py','tools/radar_world_sort_validate.py'],'Current complete trial sorter, exact equal-score row order, insertion/median/ninther/partition/heap branches, finite0..256-row triples and explicit one-partition fallback budget.'))
