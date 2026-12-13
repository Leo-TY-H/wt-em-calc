import hashlib,json,random,struct,sys
from pathlib import Path
from common import ROOT
from flat_world_oracle import FlatWorldOracle
from radar_support_validate import validate
def corpus():
 rng=random.Random(0x261069143bf1b00)
 for n in range(384):
  f=bytearray(112);cell=[1.,.3,2.,5.25,16.,256.][n%6];nx,nz=(32,48) if n<320 else (1048576,1048576);ox=-cell*(nx//2);oz=-cell*(nz//2);struct.pack_into('<8f2IB3x',f,0,ox,oz,ox+cell*nx,oz+cell*nz,ox,oz,cell,[1.,.01,10.][n%3],nx,nz,[0,1,3,4,8][n%5] if n<320 else 8);kind=n%2;struct.pack_into('<3I',f,44,kind,(n//2)%2,(n//4)%2)
  xy=[(0.,0.),(cell*.25,cell*.25),(cell*.75,cell*.25),(cell*.25,cell*.75),(cell*.75,cell*.75),(ox,oz),(ox+cell*nx,oz+cell*nz),(ox-cell,0.),(0.,oz-cell)][(n//8)%9]
  start=[xy[0],[100.,0.,-100.,1.e-5][(n//12)%4],xy[1]];direction=[[0.,-1.,0.],[.6,-.8,0.],[.1,-.01,.1],[1.,0.,0.],[0.,1.,0.],[0.,0.,0.]][(n//24)%6]
  if n>=256 and n<320:start=[rng.uniform(ox,ox+cell*nx),rng.uniform(-100.,100.),rng.uniform(oz,oz+cell*nz)];direction=[rng.uniform(-1.,1.),rng.uniform(-1.,1.),rng.uniform(-1.,1.)]
  struct.pack_into('<6f',f,56,*start,*direction);struct.pack_into('<4f3fI',f,80,[0.,1.,99.99999,100.,100.00001,1000.,300000.][(n//3)%7],*xy,17.,11.,12.,13.,20000000);yield bytes(f)
if __name__=='__main__':
 ref,binary=map(Path,sys.argv[1:3]);out=ROOT/'outputs/seeker-cm';manifest=json.loads((out/'flat-world-lowering.json').read_text());lowered=out/'flat-world-lowered.cpp'
 if hashlib.sha256(lowered.read_bytes()).hexdigest()!=manifest['source_sha256']:raise ValueError('Flat lowered source identity')
 raise SystemExit(validate(ref,binary,'flat-world','flat_world_driver.cpp',FlatWorldOracle,corpus,112,40,100000,['flat_world_machine.h','flat_world_terrain.h','radar_observation_machine.h','tools/flat_world_lift.py','tools/flat_world_oracle.py','tools/flat_world_validate.py'],'Complete current terrain ray/triangle/height/normal instructions on explicitly configured uniform-zero compressed heightfields. Exact output and instruction-count comparison, culling, edges, parallel/zero rays, interpolation triangles, quantization and large virtual-zero spans. No analytic plane shortcut.',[lowered]))
