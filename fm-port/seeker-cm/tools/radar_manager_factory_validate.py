import hashlib,json,random,struct,sys
from pathlib import Path
from common import ROOT
from radar_manager_factory_oracle import RadarFactoryOracle
from radar_support_validate import validate
def corpus():
 out=ROOT/'outputs/seeker-cm';report=json.loads((out/'radar-flight-properties.json').read_text());data=(out/'radar-flight-properties.bin').read_bytes()
 if hashlib.sha256(data).hexdigest()!=report['packet_sha256']:raise ValueError('Radar parent source identity')
 profiles=report['profiles'];rng=random.Random(0x261069145523240)
 for n in range(256):
  row=profiles[n%len(profiles)]['variants'][(n//len(profiles))%2];region=next(r for r in row['regions'] if r['kind']=='parent');f=bytearray(2816);f[:1808]=data[region['offset']:region['offset']+1808]
  f[1808:2672]=bytes(rng.randrange(256) for _ in range(864));f[2672:2688]=bytes(rng.randrange(256) for _ in range(16));struct.pack_into('<2I',f,2688,rng.getrandbits(32),n%4)
  f[2696:2816]=bytes(rng.randrange(256) for _ in range(120));f[0x2e]=(n//4)%2;f[0x2f]=(n//8)%2;f[0x458]=(n//16)%2
  #Exact boundary fixtures supplement real loaded parent/controller records.
  if n%7==0:struct.pack_into('<f',f,0x4e8,(0.,4.e-19,-4.e-19,1.,-2.)[(n//7)%5])
  yield bytes(f)
if __name__=='__main__':
 ref,binary=map(Path,sys.argv[1:3]);raise SystemExit(validate(ref,binary,'radar-factory','radar_manager_factory_driver.cpp',RadarFactoryOracle,corpus,2816,876,1000000,['radar_manager_factory.h','tools/radar_manager_factory_oracle.py','tools/radar_manager_factory_validate.py'],'Current prelaunch0x100 and flight0x260 native constructors with poisoned allocation, selective76-byte seeker and44-byte INS inheritance,16-byte activation, launch controller reset and exact sharedseed advancement/source-channel dispatch. Fullcurrent parent property records are source-hashed.'))
