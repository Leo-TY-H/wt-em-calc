import hashlib,json,struct,sys
from pathlib import Path
from common import ROOT
from radar_support_validate import validate
from radar_manager_parent_oracle import RadarParentOracle
from radar_tracking_validate import corpus as tracking_corpus
def corpus():
 out=ROOT/'outputs/seeker-cm';manifest=json.loads((out/'radar-flight-properties.json').read_text());packets=(out/'radar-flight-properties.bin').read_bytes()
 if hashlib.sha256(packets).hexdigest()!=manifest['packet_sha256']:raise ValueError('Radar parent packet identity')
 rows=[row for row in manifest['profiles'] if len(row['variants'])==2]
 if not rows:raise ValueError('No complete current radar parents')
 seeds=iter(tracking_corpus())
 for n in range(256):
  row=rows[n%len(rows)];region=row['variants'][n%2]['regions'][0];image=packets[region['offset']:region['offset']+region['bytes']];f=bytearray(2520);f[:1184]=image[:1184]
  f[0x2d]=(n//4)%2;f[0x38]=(n//8)%2;f[0x39]=(n//16)%2;f[0x84]=(n//2)%2;struct.pack_into('<2f',f,0x30,.1,20000.);f[0x48d]=(n//32)%2;f[0x498]=(n//64)%2;struct.pack_into('<Ii',f,0x490,n%2,2);struct.pack_into('<H',f,0x45a,0xffff)
  f[1184:1560]=b'\x69'*376;s=1184;f[s+8]=0 if n%7==0 else 1;struct.pack_into('<iIf',f,s+0xd0,-1,n%7,9.)
  seed=next(seeds);f[s+0xe0:s+0x138]=seed[124:212];struct.pack_into('<I',f,s+0x120,0)
  f[s+0x148:s+0x174]=bytes([0 if n%3==0 else 1,0x69,0x69,0x69])+struct.pack('<9f',5200.,1000.,20.,30.,0.,0.,2.,-1.,3.)+bytes([7,0x69,0x69,0x69])
  for at,time,px in ((1560,9.98,200.),(1616,[10.,10.01,10.02,10.2][n%4],205.)):
   quat=[0.,0.,0.,1.] if n%3 else [.1,.2,.3,.9];struct.pack_into('<14f',f,at,px,1000.,30.,*quat,250.+(at==1616)*2,3.,-4.,.01,.02,.03,time)
  struct.pack_into('<fIf2iI',f,1672,12.,n%2,[0.,.1,.25,10.][n%4],n%4,(n//2)%4,n%5)
  for j in range(4):
   at=1696+80*j;struct.pack_into('<I',f,at,j+1);f[at+2]=j%2;struct.pack_into('<3f',f,at+4,100.+j,1000.,-200.);f[at+16]=1;struct.pack_into('<f3f3f',f,at+20,9.9,6000.,1000.,0.,1.,0.,0.);f[at+48]=1;struct.pack_into('<3f',f,at+52,-50.,2.,0.);f[at+72]=1;f[at+73]=1;f[at+74]=7+j%2
  struct.pack_into('<2I',f,2016,(n//8)%2,(n//16)%2);struct.pack_into('<3d4f',f,2024,100.,1000.,-200.,0.,0.,0.,1.);struct.pack_into('<3d',f,2064,200.,1.,-2.);f[2088]=1;struct.pack_into('<15f',f,2092,1.,0.,0.,0.,1.,0.,0.,0.,1.,100.,1000.,-200.,200.,1.,-2.)
  f[2152]=1;struct.pack_into('<8f',f,2156,.98,.02,-.01,.01,-.02,.03,5000.,150.)
  f[2188:2232]=bytes([1,0x69,0x69,0x69])+struct.pack_into('<9f',5400.,900.,-20.,50.,-3.,0.,2.,0.,-1.)+bytes([8,0x69,0x69,0x69]);struct.pack_into('<5f',f,2232,.15,-.1,.01,-.02,.03)
  f[2252:2340]=seed[124:212];struct.pack_into('<I',f,2252+64,0);struct.pack_into('<f',f,2252+32,[0.,.0001,.01,1.][n%4]);f[2252+37]=n%2;f[2252+48]=(n//2)%2
  struct.pack_into('<5fIf',f,2340,.2,-.3,.04,-.05,.06,n%2,1.5);struct.pack_into('<I',f,2368,n%3)
  for j in range(8):struct.pack_into('<if',f,2372+8*j,101+j,.1*j)
  struct.pack_into('<I10f',f,2436,(n//8)%2,.4,-.3,.2,-.2,.7,-.6,1.,.5,1.25,.75);struct.pack_into('<8fIf',f,2480,1.1,-2.2,3.3,4.4,5.5,-6.6,7.7,8.8,(n//2)%2,.2);yield bytes(f)
if __name__=='__main__':
 ref,binary=map(Path,sys.argv[1:3]);raise SystemExit(validate(ref,binary,'radar-parent','radar_manager_parent_driver.cpp',RadarParentOracle,corpus,2520,388,800000,['radar_manager_parent.h','radar_manager_flight.h','radar_manager_phase.h','tools/radar_manager_parent_oracle.py','tools/radar_manager_parent_validate.py'],'Complete current145524c20 parent state/control-call chronology, inactive publication, SARH/ARH provider selection, projection/INS handoff, phase transitions and closing-velocity guidance inputs. Child results supplied, native source selector and head direction execute; paired component suites certify numerical children.'))
