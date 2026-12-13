import random,struct,sys
from pathlib import Path
from radar_support_sensor_oracle import RadarSensorOracle
from radar_support_validate import validate
def corpus():
 rng=random.Random(0x2610691436ab0c0)
 for n in range(512):
  f=bytearray(144);operation=int(n>=256);kind=n%5;family=4 if not operation else (2,4,7,1)[(n//5)%4];mask=(1<<((n//5)%18)) if operation else 0x7ff
  struct.pack_into('<5I5i',f,0,kind,operation,family,mask,(n//7)%3,0 if n%4 else -1,0 if n%6 else -1,0 if n%8 else -1,(n//3)%3-1,(n//9)%3-1)
  for j in range(3):struct.pack_into('<iI2f',f,40+j*16,(n+j)%8,rng.choice([0xffffffff,0x8000,0x10000,0x7ff,0x100]),rng.uniform(0,100),rng.uniform(0,2))
  struct.pack_into('<2IfIf2I3f2I',f,88,(n//4)%2,(n//3)%2,(0.,1.1920928955078125e-7,2.384185791015625e-7,.5)[n%4],0x8000 if n%2 else 0x10000,.1,0x8000,0x10000,*[rng.uniform(-1,1) for _ in range(3)],0xffffffff if n%11==0 else 123,1)
  #All ordinary source cases have family4 and band0..10; nativeclassdomain is0..7.
  #Maximum-only cases include actual family2 and both illumination priorities.
  yield bytes(f)
if __name__=='__main__':
 ref,binary=map(Path,sys.argv[1:3]);raise SystemExit(validate(ref,binary,'radar-sensor','radar_support_sensor_driver.cpp',RadarSensorOracle,corpus,144,68,150000,['radar_support_sensor_source.h','tools/radar_support_sensor_oracle.py','tools/radar_support_sensor_validate.py'],'Original full sensor source functions on proven zero-emission branches, all native class values0..7, current LDS exclusion mask, nonempty radar mode/illumination state, and complete native maximum leaves including firstmatchingrow. Active family2 emission is outside this corpus and remains dependency.'))
