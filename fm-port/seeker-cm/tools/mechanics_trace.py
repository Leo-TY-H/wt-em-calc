"""Read-only current optical mechanics recovery with bounded retained assembly."""
import hashlib,json,sys
from pathlib import Path
from common import ROOT,current_pe,references,BUILD,BINARY_SHA256

FUNCTIONS={0x14414ac50:'optical property loading',0x14414b790:'candidate wrapper',
 0x14414ba40:'candidate response',0x14414c270:'state initialization',
 0x14414c470:'observation parent',0x144150e80:'band candidate service',
 0x144151960:'observation support',0x144151df0:'mode update',
 0x1414311d0:'projectile signature virtual caller',
 0x141445a90:'alternate projectile signature caller'}
def main():
 ref=Path(sys.argv[1]);binary=Path(sys.argv[2]);pe=current_pe(ref,binary)
 _,Budget=references(ref);out=ROOT/'outputs/seeker-cm';budget=Budget(out,'optical-mechanics-static')
 entries=[];pilot=None;total=0
 for address,label in FUNCTIONS.items():
  start,end=pe.function(address)
  if start!=address:raise ValueError('Unexpected function boundary')
  text=pe.disassembly(start,end).encode();total+=len(text)
  if pilot is None:
   pilot={'code_bytes':end-start,'assembly_bytes':len(text)}
   estimate=sum(pe.function(a)[1]-a for a in FUNCTIONS)*len(text)/(end-start)
   if estimate>20_000_000:raise ValueError('Static evidence projection exceeds allowance')
  path=out/f'static/{address:x}.asm'
  budget.write(path,lambda f,data=text:f.write(data),kind='diagnostic')
  entries.append({'role':label,'role_status':'static call-chain interpretation; dynamic state validation pending',
                  'start':hex(start),'end':hex(end),'code_sha256':hashlib.sha256(pe.read(start,end-start)).hexdigest(),
                  'assembly':str(path.relative_to(out)),'bytes':len(text)})
 calls=pe.references(list(FUNCTIONS))
 report={'build':BUILD,'binary_sha256':BINARY_SHA256,'method':'PE bytes and Capstone disassembly',
  'pilot':pilot,'retained_assembly_bytes':total,'functions':entries,
  'call_references':[{k:hex(v) if isinstance(v,int) else v for k,v in row.items()} for row in calls],
  'numerical_validation':'not performed by static recovery','source':str(Path(__file__).relative_to(ROOT)),
  'source_sha256':hashlib.sha256(Path(__file__).read_bytes()).hexdigest()}
 budget.json(out/'optical-mechanics-static.json',report)
 print(json.dumps({'functions':len(entries),'assembly_bytes':total,'pilot':pilot,'budget':budget.status()}))
 return budget.finish()
if __name__=='__main__':raise SystemExit(main())
