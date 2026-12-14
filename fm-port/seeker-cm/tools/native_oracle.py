"""Execute only two audited game functions in Unicorn, with supplied loaded inputs.

No calls into a running game. No substituted math, native stubs, or host physics.
Thermal mode is disabled in this domain; other globals are explicit query inputs.
"""
import hashlib
import struct
import capstone as cs
import unicorn as uc
from unicorn import x86_const as x
from common import current_pe

FUNCTIONS={
    0x146c6e9a0:(0x146c6f866,'2952ba227216de4df60693d120693102895f6f6b76a7fbb458dc170c8048231a'),
    0x143881b20:(0x143881f6b,'cc60bfedacf48bf5249e3f05b35fe29b1c0bd6a728688aeeea4b9725801cc66d'),
    0x1438824a0:(0x143882d69,'9c5082951e318b3ac1f997099fa2a71d2c1ccad1833c21428874a761fadf42d7')}

class Oracle:
    def __init__(self, repo, binary):
        self.pe=current_pe(repo,binary); self.pages=set()
        self.m=uc.Uc(uc.UC_ARCH_X86,uc.UC_MODE_64)
        md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64); md.detail=True
        for a,(b,h) in FUNCTIONS.items():
            data=self.pe.read(a,b-a)
            if hashlib.sha256(data).hexdigest()!=h: raise ValueError('Function audit changed')
            self.map(a,data)
            for ins in md.disasm(data,a):
                for operand in ins.operands:
                    if operand.type==cs.x86.X86_OP_MEM and operand.mem.base==cs.x86.X86_REG_RIP:
                        addr=ins.address+ins.size+operand.mem.disp
                        n=max(operand.size,16)
                        self.map(addr,self.pe.read(addr,n) if self.pe.offset(addr) is not None else bytes(n))
        self.base=0x220000000; self.sp=self.base+0x18008; self.stop=self.base+0x1f000
        self.map(self.base,bytes(0x20000)); self.m.mem_write(self.stop,b'\xc3')
        for addr,n in ((0x146ca1650,257),(0x1476b8520,257),(0x146ca1e60,64)):
            self.map(addr,self.pe.read(addr,n*8))
        self.map(0x147b672f8,bytes(4)) # Explicit SSE dispatch for this oracle domain
        self.props=self.base+0x1000; self.out=self.base+0x2000
        self.geometry=self.base+0x3000; self.body=self.base+0x4000; self.direction=self.base+0x5000
        self.m.hook_add(uc.UC_HOOK_BLOCK,self.guard)
        self.native_power=None;self.cpu_dispatch=0
        self.m.hook_add(uc.UC_HOOK_CODE,self.power_dispatch,begin=0x146c6e9a0,end=0x146c6e9a0)

    def power_dispatch(self,m,address,size,_):
        if not self.cpu_dispatch:return
        from native_power_windows import NativePower
        if self.native_power is None:self.native_power=NativePower(self.pe)
        values=[struct.unpack('<f',struct.pack('<I',m.reg_read(reg)&0xffffffff))[0] for reg in (x.UC_X86_REG_XMM0,x.UC_X86_REG_XMM1)]
        value=self.native_power.power(*values,dispatch=self.cpu_dispatch)
        m.reg_write(x.UC_X86_REG_XMM0,struct.unpack('<I',struct.pack('<f',value))[0])
        sp=m.reg_read(x.UC_X86_REG_RSP);ret=struct.unpack('<Q',m.mem_read(sp,8))[0]
        m.reg_write(x.UC_X86_REG_RSP,sp+8);m.reg_write(x.UC_X86_REG_RIP,ret)

    def map(self,a,data):
        # The operand scans in the component oracles map 16 bytes per rip-relative operand.
        # Text keys and constant frames passed by address are longer ("additiveBulletMod",
        # the identity frame at 1472a91f4), so a 16-byte image of file data is widened to the
        # game's own next bytes instead of leaving zeros after it.
        if len(data)==16 and self.pe.offset(a) is not None and self.pe.offset(a+63) is not None and bytes(data)==self.pe.read(a,16):
            data=self.pe.read(a,64)
        for page in range(a&~4095,((a+len(data)-1)&~4095)+1,4096):
            if page not in self.pages: self.m.mem_map(page,4096); self.pages.add(page)
        self.m.mem_write(a,data)

    def guard(self,m,address,size,_):
        if not any(a<=address<b for a,(b,_) in FUNCTIONS.items()):
            raise RuntimeError(f'Unexpected original-code path {address:#x}')

    def write(self,a,fmt,*v): self.m.mem_write(a,struct.pack(fmt,*v))

    def evaluate(self,props,query,thermal_settings=None,cpu_dispatch=0):
        self.cpu_dispatch=cpu_dispatch
        if len(props)!=0x348 or len(query)!=100: raise ValueError('wire size')
        family,mask,own=struct.unpack_from('<3I',query)
        age,scale,radius,*motion=struct.unpack_from('<11f',query,12)
        vm,im,rm,thermal=struct.unpack_from('<4I',query,56)
        ve,ie,pos,side,neg,cap,dop=struct.unpack_from('<7f',query,72)
        if thermal and thermal_settings is None: raise ValueError('Missing thermal state')
        self.m.mem_write(self.props,props); self.m.mem_write(self.out-16,b'\xa5'*92)
        self.m.mem_write(self.geometry,bytes(52)); self.m.mem_write(self.body,bytes(56))
        self.write(self.geometry,'<f',motion[3]); self.write(self.geometry+48,'<f',motion[4])
        self.write(self.direction,'<3f',*motion[:3]); self.write(self.body+28,'<3f',*motion[5:])
        if thermal_settings is not None:
            height,height_cap,sea,ratio,exponent,rows=thermal_settings
            self.write(self.body+4,'<f',height)
            for addr,value in ((0x147b23d00,height_cap),(0x147b23cf8,sea),(0x14805f0a8,ratio),(0x14805f0b0,exponent)):
                self.map(addr,struct.pack('<f',value))
            self.map(0x14805f0c0,struct.pack('<I',len(rows)))
            self.map(0x14805f0b8,struct.pack('<Q',self.base+0x7000))
            for i,row in enumerate(rows):self.write(self.base+0x7000+12*i,'<3f',*row)
        for a,v in ((0x14805f084,vm),(0x14805f0d8,im),(0x14805f15c,rm),(0x14805f0e8,thermal)):
            self.map(a,struct.pack('<I',v))
        for a,v in ((0x14805f07c,ve),(0x14805f0a4,ie),(0x14805f150,pos),
                    (0x14805f154,side),(0x14805f158,neg),(0x147b27878,cap),(0x147b2787c,dop)):
            self.map(a,struct.pack('<f',v))
        self.m.mem_write(self.sp,bytes(0x100)); self.write(self.sp,'<Q',self.stop)
        self.write(self.sp+0x28,'<f',radius); self.write(self.sp+0x30,'<f',age)
        self.write(self.sp+0x38,'<I',family); self.write(self.sp+0x40,'<I',mask)
        self.write(self.sp+0x48,'<f',scale); self.write(self.sp+0x50,'<Q',self.direction)
        self.write(self.sp+0x58,'<I',own)
        for reg,v in ((x.UC_X86_REG_RCX,self.out),(x.UC_X86_REG_RDX,self.geometry),
                      (x.UC_X86_REG_R8,self.props),(x.UC_X86_REG_R9,self.body),
                      (x.UC_X86_REG_RSP,self.sp),(x.UC_X86_REG_MXCSR,0x1f80)):
            self.m.reg_write(reg,v)
        self.m.emu_start(0x1438824a0,self.stop,count=50000)
        if self.m.reg_read(x.UC_X86_REG_RIP)!=self.stop: raise RuntimeError('Instruction budget exhausted')
        if bytes(self.m.mem_read(self.props,0x348))!=props: raise AssertionError('Native input modified')
        if bytes(self.m.mem_read(self.out-16,16))!=b'\xa5'*16 or bytes(self.m.mem_read(self.out+60,16))!=b'\xa5'*16:
            raise AssertionError('Native output canary')
        return bytes(self.m.mem_read(self.out,60))
