"""Synthetic numerical fixtures, not claimed in-game engagements or asset loads."""
import random
import struct

SEED=0x2610069
def f32(x): return struct.unpack('<f',struct.pack('<f',x))[0]
def adjacent(x,step):
    b=struct.unpack('<I',struct.pack('<f',x))[0]
    return struct.unpack('<f',struct.pack('<I',b+step))[0]

def cases():
    rng=random.Random(SEED)
    profiles=[(0.,.4,4.,4.4),(.05,.1,12.,15.),(0.,0.,0.,0.),(0.,1.,3.,3.),
              (2.,1.,4.,3.),(-2.,-1.,1.,2.),(0.,1e-20,1e-19,2e-19)]
    ages=[-1.,-0.,0.,1e-20,1e-19,.05,.1,.4,1.,2.,3.,4.,4.4,12.,15.,20.]
    ages += [adjacent(v,d) for v in (.05,.1,.4,4.,4.4,12.,15.) for d in (-1,1)]
    masks=[0,1,2,4,0x3ff,0x400,0x20000,0x3ffff,0x80000000,0xffffffff]
    # All bands independently, all key endpoints and families, union masks,
    # finite extent/aspect, cloud true/false/exact byte==1, own-emission toggles.
    for i in range(6144):
        p=bytearray(0x348)
        for base,count in ((0,1),(0x20,10),(0x13c,18)):
            for j in range(count):
                profile=profiles[(i+j)%len(profiles)]
                vals=(rng.uniform(-.5,3),rng.uniform(-2,30000),rng.uniform(-1,7),*profile)
                if i%17==0: vals=(-0.,0.,-0.,*profile)
                struct.pack_into('<7f',p,base+j*28,*vals)
        struct.pack_into('<I',p,0x1c,(0,1,2,0xffffffff)[i%4])
        struct.pack_into('<I',p,0x138,(0,1,4,0x3ff,0x80000000)[i%5])
        struct.pack_into('<I',p,0x334,(0,1,0x20000,0xffffffff)[(i//4)%4])
        p[0x33c]=(0,1,2)[(i//12)%3]
        struct.pack_into('<f',p,0x344,(0.,.2,10.,100.)[i%4])
        family=(1,3,4)[i%3]
        selector=(i//3)%(18+len(masks))
        mask=(1<<selector) if selector<18 else masks[selector-18]
        direction=(-1.5,-1.,-.5,-0.,0.,.5,1.,1.5)[(i//3)%8]
        age=ages[(i//9)%len(ages)] if i%4 else rng.uniform(-2,20)
        q=struct.pack('<3I11f4I7f',family,mask,(i//6)%2,age,
            (0.,.25,1.,3.)[(i//3)%4],(0.,1.,35.,75.,100.)[(i//15)%5],
            direction,.25,-.5,0. if i%7==0 else 2.,0. if i%7==0 else 5.,
            (0.,1.,-150.)[i%3],2.,-3.,
            (0,1,2)[(i//2)%3],(0,4,0x3ff)[(i//5)%3],(0,1,0x20000)[(i//7)%3],0,
            3.,2.,.2,1.,.4,(35.,75.)[(i//4)%2],.1)
        yield f'case-{i:04d}',bytes(p),q

def errors():
    _,p,q=next(cases()); p=bytearray(p); q=bytearray(q)
    struct.pack_into('<I',q,0,99)
    yield 'unsupported-family',bytes(p),bytes(q),1
    struct.pack_into('<I',q,0,4); struct.pack_into('<I',q,4,4)
    struct.pack_into('<I',q,60,4); struct.pack_into('<I',q,68,1)
    yield 'thermal-dependency',bytes(p),bytes(q),2
    struct.pack_into('<I',q,68,0); struct.pack_into('<f',q,12,float('nan'))
    yield 'nan-age',bytes(p),bytes(q),1
    struct.pack_into('<f',q,12,1.); struct.pack_into('<f',p,0,float('inf'))
    yield 'nonfinite-property',bytes(p),bytes(q),1
