import hashlib,json,struct,sys
from pathlib import Path
from common import ROOT
from radar_support_validate import validate
from radar_observation_sampled_oracle import RadarSampledOracle
def corpus():
 out=ROOT/'outputs/seeker-cm';properties=json.loads((out/'radar-properties.json').read_text());images=(out/'radar-properties.bin').read_bytes();common=json.loads((out/'radar-common-globals.json').read_text());globals_image=(out/'radar-common-globals.bin').read_bytes()
 if hashlib.sha256(images).hexdigest()!=properties['packet_sha256'] or hashlib.sha256(globals_image).hexdigest()!=common['packet_sha256']:raise ValueError('Sampled ground profile identity')
 eligible=[row for row in properties['profiles'] if row['family']==1]
 if not eligible:raise ValueError('No current radar profiles')
 for n in range(96):
  f=bytearray(1656);dispatch=n%2;row=eligible[n%len(eligible)];offset=row['offset']+dispatch*0x408;image=images[offset:offset+0x408];f[:336]=image[0x18:0x168];f[336:444]=image[0x168:0x1d4]
  if n%24==0:f[0x3c]=0
  if n%24==1:struct.pack_into('<I',f,0x124,2)
  # Trial positions and velocities are supplied numerical test inputs; loaded
  # antenna/gate constants remain original current packets.
  for sample in range(4):
   frame=[.8,-.6,0.,.6,.8,0.,0.,0.,1.,(500. if sample>=2 and n%3 else 0.),[50.,500.,2000.][n%3],0.,200.+sample*10,0.,0.,0.];struct.pack_into('<16f',f,444+sample*64,*frame)
  struct.pack_into('<8fI',f,444+0x110,[1000.,5000.,20000.][(n//3)%3],0.,0.,[-100.,0.,150.][(n//9)%3],0.,0.,0.,0.,0x322bcc77);struct.pack_into('<I',f,444+0x134,(n//27)%3);f[444+0x138]=n%2;f[444+0x139]=(n//2)%2
  regions=common['rows'][dispatch]['regions']
  for region in regions:
   data=globals_image[region['offset']:region['offset']+region['bytes']];address=int(region['address'],16)
   if address==0x14808d900:
    if len(data)!=352:raise ValueError('Common global span')
    f[764:1116]=data
   else:
    j=(address-0x400000)//0x1000
    if not 0<=j<5 or len(data)>96:raise ValueError('Current ground fixture curve bound; expand writer capacity without dropping cases')
    f[1116+j*96:1116+j*96+len(data)]=data
  struct.pack_into('<12fi',f,1596,*[10.+i for i in range(12)],123);struct.pack_into('<2I',f,1648,dispatch,0);yield bytes(f)
if __name__=='__main__':
 ref,binary=map(Path,sys.argv[1:3]);out=ROOT/'outputs/seeker-cm';manifest=json.loads((out/'radar-ground-lowering.json').read_text());lowered=out/'radar-ground-lowered.cpp'
 if hashlib.sha256(lowered.read_bytes()).hexdigest()!=manifest['source_sha256']:raise ValueError('Lowered source identity')
 raise SystemExit(validate(ref,binary,'radar-sampled','radar_observation_sampled_driver.cpp',RadarSampledOracle,corpus,1656,56,200000,['radar_observation_machine.h','radar_observation_sampled.h','tools/radar_observation_lift.py','tools/radar_observation_sampled_oracle.py','tools/radar_observation_sampled_validate.py'],'Complete current sampled-ground numerical kernel and point-response child, lowered instruction/control-flow order compared with original instructions; current original-loaded radar/ground profiles, both exp dispatches and explicit four-sample kinematics. Profiling disabled; no analytical substitution. Browser timing remains a separate required integration check.',[lowered]))
