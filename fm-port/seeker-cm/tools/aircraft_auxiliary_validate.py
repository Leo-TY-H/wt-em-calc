import random,struct,sys
from pathlib import Path
from radar_support_validate import validate
from aircraft_auxiliary_oracle import AircraftAuxiliaryOracle
def corpus():
 rng=random.Random(0x261069140e5dd60)
 for n in range(384):
  f=bytearray(512);struct.pack_into('<4I2f3fI7f3I',f,0,(1,2,3,4,6,7)[n%6],(0,1,2,3)[(n//6)%4],1,2,(0.,.0005,.001,10.)[(n//24)%4],5.,.3,-.2,1.,(0,1,2)[(n//96)%3],2.,1.,-2.,3.,4.,5.,6.,n%3,(n//3)%3,(n//9)%4)
  for j in range(3):struct.pack_into('<HHI',f,80+j*8,j%2,0,(0,65,130,0xffffffff,192)[(n+j)%5])
  struct.pack_into('<3f3Q',f,104,1000.,100.,-200.,0 if n%2 else 1,0 if n%3 else 2,4)
  for j in range(32):struct.pack_into('<f',f,144+j*4,rng.uniform(-2,2))
  for j in range(4):struct.pack_into('<13f2I',f,272+j*60,(0.,.1,2.,10.)[(n+j)%4],*[rng.uniform(-3,3) for _ in range(12)],rng.getrandbits(32),rng.getrandbits(32))
  yield bytes(f)
if __name__=='__main__':
 ref,binary=map(Path,sys.argv[1:3]);raise SystemExit(validate(ref,binary,'aircraft-auxiliary','aircraft_auxiliary_driver.cpp',AircraftAuxiliaryOracle,corpus,512,180,300000,['aircraft_auxiliary.h','tools/aircraft_auxiliary_oracle.py','tools/aircraft_auxiliary_validate.py'],'Original1430fd120/1430f8260 weighted aggregation with supplied child records, and complete140e5dd60 including active-part masks and actual bone-matrix arithmetic.'))
