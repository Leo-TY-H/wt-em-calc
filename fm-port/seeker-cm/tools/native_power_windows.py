"""Execute the audited scalar power function in this isolated Python process.

No running game is opened. Only its read-only file bytes are copied into private
test-process pages. The narrow domain avoids the CRT exception-reporting calls.
"""
import ctypes,hashlib,struct
import capstone as cs

class NativePower:
 def __init__(self,pe):
  self.kernel=ctypes.WinDLL('kernel32',use_last_error=True);k=self.kernel
  k.VirtualAlloc.argtypes=[ctypes.c_void_p,ctypes.c_size_t,ctypes.c_ulong,ctypes.c_ulong];k.VirtualAlloc.restype=ctypes.c_void_p
  k.VirtualProtect.argtypes=[ctypes.c_void_p,ctypes.c_size_t,ctypes.c_ulong,ctypes.POINTER(ctypes.c_ulong)]
  k.VirtualFree.argtypes=[ctypes.c_void_p,ctypes.c_size_t,ctypes.c_ulong]
  self.pages={};self.scratch=[];self.readonly=set()
  # Small host capability/rounding helpers, unrelated to game algorithms.
  def helper(code,restype,args=()):
   p=k.VirtualAlloc(None,4096,0x3000,4)
   if not p:raise ctypes.WinError(ctypes.get_last_error())
   self.scratch.append(p);ctypes.memmove(p,code,len(code));old=ctypes.c_ulong()
   if not k.VirtualProtect(p,4096,0x20,ctypes.byref(old)):raise ctypes.WinError(ctypes.get_last_error())
   return ctypes.WINFUNCTYPE(restype,*args)(p)
  cpuid=helper(bytes.fromhex('53b8010000000fa289c85bc3'),ctypes.c_uint)
  flags=cpuid();required=(1<<12)|(1<<27)|(1<<28)
  if flags&required!=required:raise RuntimeError('Original AVX/FMA oracle requires host FMA, AVX and OSXSAVE')
  xgetbv=helper(bytes.fromhex('31c90f01d0c3'),ctypes.c_uint)
  if xgetbv()&6!=6:raise RuntimeError('OS has not enabled AVX state')
  self.getcsr=helper(bytes.fromhex('4883ec080fae1c248b04244883c408c3'),ctypes.c_uint)
  self.setcsr=helper(bytes.fromhex('4883ec08890c240fae14244883c408c3'),None,(ctypes.c_uint,))
  start,end=0x146c6e9a0,0x146c6f866;data=pe.read(start,end-start)
  if hashlib.sha256(data).hexdigest()!='2952ba227216de4df60693d120693102895f6f6b76a7fbb458dc170c8048231a':raise ValueError('Power function audit mismatch')
  self.map(start,data)
  md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
  for ins in md.disasm(data,start):
   for op in ins.operands:
    if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
     a=ins.address+ins.size+op.mem.disp;n=max(op.size,16);self.map(a,pe.read(a,n) if pe.offset(a) is not None else bytes(n))
  for a,n in ((0x146ca1650,257),(0x1476b8520,257),(0x146ca1e60,64)):self.map(a,pe.read(a,n*8))
  old=ctypes.c_ulong()
  if not k.VirtualProtect(start&~65535,65536,0x20,ctypes.byref(old)):raise ctypes.WinError(ctypes.get_last_error())
  self.readonly.add(start&~65535)
  self.fn=ctypes.WINFUNCTYPE(ctypes.c_float,ctypes.c_float,ctypes.c_float)(start);self.calls=0
  self.exp_fn=None;self.pe=pe;self.exp_calls=0;self.scalar_functions={};self.scalar_calls={};self.scalar_hashes={}
 def map(self,a,data):
  changed=[]
  for page in range(a&~65535,((a+len(data)-1)&~65535)+1,65536):
   if page not in self.pages:
    p=self.kernel.VirtualAlloc(page,65536,0x3000,4)
    if p!=page:raise RuntimeError(f'Cannot reserve original private test address {page:x}')
    self.pages[page]=p
   if page in self.readonly:
    old=ctypes.c_ulong()
    if not self.kernel.VirtualProtect(page,65536,4,ctypes.byref(old)):raise ctypes.WinError(ctypes.get_last_error())
    changed.append(page)
  try:ctypes.memmove(a,data,len(data))
  finally:
   for page in changed:
    old=ctypes.c_ulong()
    if not self.kernel.VirtualProtect(page,65536,0x20,ctypes.byref(old)):raise ctypes.WinError(ctypes.get_last_error())
 def power(self,base,exponent,dispatch=1):
  if not (2**-8<=base<=2**8 and -10<=exponent<=10):raise ValueError('Outside ordinary-return native oracle domain')
  ctypes.c_uint.from_address(0x147b672f8).value=dispatch
  old=self.getcsr();self.setcsr(0x1f80)
  try:self.calls+=1;return self.fn(base,exponent)
  finally:self.setcsr(old)
 def close(self):
  for p in list(self.pages.values())+self.scratch:self.kernel.VirtualFree(p,0,0x8000)
  self.pages.clear();self.scratch.clear();self.readonly.clear()
 def exp(self,value,dispatch=1):
  scaled=float(value)*92.33248261689366
  if not -9600.<=scaled<8192.:raise ValueError('Exp exceptional return uses its separate oracle path')
  if self.exp_fn is None:
   start,end=0x146c2f9a0,0x146c2fc47;data=self.pe.read(start,end-start);self.map(start,data)
   md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
   for ins in md.disasm(data,start):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      a=ins.address+ins.size+op.mem.disp;n=max(op.size,16);self.map(a,self.pe.read(a,n) if self.pe.offset(a) is not None else bytes(n))
   old=ctypes.c_ulong()
   if not self.kernel.VirtualProtect(start&~65535,65536,0x20,ctypes.byref(old)):raise ctypes.WinError(ctypes.get_last_error())
   self.readonly.add(start&~65535)
   self.exp_fn=ctypes.WINFUNCTYPE(ctypes.c_float,ctypes.c_float)(start)
  ctypes.c_uint.from_address(0x147b672f8).value=dispatch
  old=self.getcsr();self.setcsr(0x1f80)
  try:self.exp_calls+=1;return self.exp_fn(value)
  finally:self.setcsr(old)
 def scalar(self,name,value,dispatch=1):
  # Ordinary-return domains only. Never map or invoke CRT errno/TLS services.
  ranges={'sin':(0x146c6fc60,0x146c70356,-8.,8.),'cos':(0x146c70360,0x146c7085f,-8.,8.),'log':(0x146c2f5a0,0x146c2f996,9.999999974752427e-7,1.e6)}
  start,end,low,high=ranges[name]
  if not low<=value<=high:raise ValueError('Scalar outside audited ordinary-return domain')
  if name not in self.scalar_functions:
   code=self.pe.read(start,end-start);self.scalar_hashes[name]=hashlib.sha256(code).hexdigest();self.map(start,code)
   md=cs.Cs(cs.CS_ARCH_X86,cs.CS_MODE_64);md.detail=True
   for ins in md.disasm(code,start):
    for op in ins.operands:
     if op.type==cs.x86.X86_OP_MEM and op.mem.base==cs.x86.X86_REG_RIP:
      a=ins.address+ins.size+op.mem.disp;n=max(op.size,16);self.map(a,self.pe.read(a,n) if self.pe.offset(a) is not None else bytes(n))
   if name=='log':
    for a in (0x146ca2460,0x146ca2670,0x146ca2880):self.map(a,self.pe.read(a,129*4))
   for page in range(start&~65535,((end-1)&~65535)+1,65536):
    old=ctypes.c_ulong()
    if not self.kernel.VirtualProtect(page,65536,0x20,ctypes.byref(old)):raise ctypes.WinError(ctypes.get_last_error())
    self.readonly.add(page)
   self.scalar_functions[name]=ctypes.WINFUNCTYPE(ctypes.c_float,ctypes.c_float)(start);self.scalar_calls[name]=0
  ctypes.c_uint.from_address(0x147b672f8).value=dispatch
  old=self.getcsr();self.setcsr(0x1f80)
  try:self.scalar_calls[name]+=1;return self.scalar_functions[name](value)
  finally:self.setcsr(old)
