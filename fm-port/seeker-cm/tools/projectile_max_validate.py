import hashlib,json,struct,sys
from pathlib import Path
from common import ROOT
from radar_support_validate import validate
from projectile_max_oracle import ProjectileMaximumOracle
def corpus():
 out=ROOT/'outputs/seeker-cm';raw=(out/'rocket-signature-fixtures.bin').read_bytes();report=json.loads((out/'rocket-signature-validation.json').read_text())
 if hashlib.sha256(raw).hexdigest()!=report['input_sha256']:raise ValueError('Rocket source fixture identity')
 selected=[raw[at:at+1472] for at in range(0,len(raw),1472) if struct.unpack_from('<I',raw,at)[0]==1]
 for n,base in enumerate(selected):
  f=bytearray(base)+bytearray(72);struct.pack_into('<5f',f,1472,(-50.,0.,1000.,4000.,24000.)[n%5],18300.,288.16,.003,8.5)
  for j in range(4):struct.pack_into('<3f',f,1492+j*12,j*6000.,1./6000.,.3+j*.2)
  struct.pack_into('<I',f,1540,n%5)
  if n%2:struct.pack_into('<I',f,540,1)
  yield bytes(f)
if __name__=='__main__':
 ref,binary=map(Path,sys.argv[1:3]);raise SystemExit(validate(ref,binary,'projectile-max','projectile_max_driver.cpp',ProjectileMaximumOracle,corpus,1544,8,1500000,['projectile_max_signature.h','tools/projectile_max_oracle.py','tools/projectile_max_validate.py'],'Actual141415840→143882d70→143881f70→143881b20, including thermal and all24 retained paired CM signature/motor definitions. Original setup-query invocation is separate from the compared maximum call.'))
