import hashlib,json,struct,sys
from pathlib import Path
from common import ROOT
from radar_support_validate import validate
from radar_manager_oracle import RadarManagerOracle
from radar_tracking_validate import corpus as tracking_corpus
class Oracle(RadarManagerOracle):
 @property
 def native_math(self):return self.radar_math
 @native_math.setter
 def native_math(self,value):self.radar_math=value
def corpus():
 out=ROOT/'outputs/seeker-cm';metadata=json.loads((out/'radar-properties.json').read_text());images=(out/'radar-properties.bin').read_bytes()
 if hashlib.sha256(images).hexdigest()!=metadata['packet_sha256']:raise ValueError('Radar manager profile identity')
 rows=metadata['profiles'];seeds=iter(tracking_corpus())
 for n in range(128):
  f=bytearray(1680);row=rows[n%len(rows)];offset=row['offset'];f[:1032]=images[offset:offset+1032];count=1+(n//16)%2
  if count==2:f[0x1d4:0x394]=f[0x14:0x1d4]
  struct.pack_into('<I',f,16,count);seed=next(seeds);f[1032:1120]=seed[124:212];struct.pack_into('<I',f,1096,n%count)
  for at,now in ((1120,10.),(1164,10.+[0.,.000001,1/48.,.1][n%4])):struct.pack_into('<11f',f,at,200.+(at==1164)*5,1000.,0.,0.,.6 if n%3==0 else 0.,0.,.8 if n%3==0 else 1.,250.,3.,-4.,now)
  f[1208:1256]=seed[328:376];f[1208]=n%3;f[1256]=1;struct.pack_into('<12f',f,1260,1.,0.,0.,0.,1.,0.,0.,0.,1.,0.,1000.,0.)
  mode=n%10;struct.pack_into('<IfIIIfIf',f,1320,mode,1.+n/48.,1 if mode==7 else (n//10)%2,(n//20)%2,(n//40)%2,.2,(n//64)%2,9.)
  struct.pack_into('<5f',f,1352,1.,2.,3.,4.,5.);f[1372:1440]=b'\x69'*68;struct.pack_into('<I',f,1372,3)
  for channel in range(2):
   at=1440+channel*120;struct.pack_into('<I6fi',f,at,int((n+channel)%3!=0),.99,.02,-.01,4900.+channel*100.,200.+channel*10.,2.+channel,700+channel);struct.pack_into('<iff4BfI',f,at+32,123+channel,456.+channel,9.8,1,n%2,0x69,0x69,.75,2)
   for j in range(8):struct.pack_into('<if',f,at+56+j*8,900+j,.1*j)
  yield bytes(f)
if __name__=='__main__':
 ref,binary=map(Path,sys.argv[1:3]);raise SystemExit(validate(ref,binary,'radar-manager','radar_manager_driver.cpp',Oracle,corpus,1680,200,250000,['radar_manager.h','radar_properties.h','tools/radar_manager_oracle.py','tools/radar_manager_validate.py'],'Current full radar mode numerical chronology0..6/8 and unknown-mode8 arm, suppressed mode7 coast, supplied observer records/call-state digest, two channels, original shared filtering/designation. Unsuppressed world search is a separate composition boundary.'))
