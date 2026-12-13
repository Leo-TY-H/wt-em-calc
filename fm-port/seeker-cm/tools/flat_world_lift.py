"""Bounded exact current heightfield instruction lowering; final batch only."""
import hashlib,json,sys
from pathlib import Path
from common import ROOT,current_pe,references,sha
from radar_observation_lift import Lower
FUNCTIONS={0x143bf1b00:'ray_heightfield',0x143bf6b40:'ray_cell',0x143bf1660:'height_normal',0x143bf67e0:'cell_heights',0x143bf6530:'height_blend',0x14348d970:'cell_samples',0x14348de30:'sample_height'}
LEAF={0x14348de30:0x14348de96}
class FlatLower(Lower):
 def __init__(self,pe):super().__init__(pe,FUNCTIONS,LEAF,'flat_world_machine.h','flat_lift')
def main():
 ref,binary=map(Path,sys.argv[1:3]);out=ROOT/'outputs/seeker-cm';_,Budget=references(ref);plan=json.loads((out/'connected-mechanisms-plan.json').read_text());ledger=json.loads((out/'.benchmark-output.json').read_text())
 if ledger['total_limit']!=plan['ceiling_bytes']:raise ValueError('Wait for retained ceiling')
 budget=Budget(out,'flat-world-lowering',limits={'summary':1000000,'diagnostic':25000000,'total':plan['ceiling_bytes']},reason=plan['purpose']);lower=FlatLower(current_pe(ref,binary));code=lower.source().encode()
 if len(code)>1000000:raise ValueError('Flat generated source ceiling')
 if not budget.write(out/'flat-world-lowered.cpp',lambda f:f.write(code),kind='diagnostic'):raise ValueError('Flat lowering evidence not retained')
 report={'status':'generated_not_validated','original_code_sha256':lower.hashes,'instruction_counts':lower.counts,'child_calls':sorted(lower.calls),'required_dynamic_ranges':lower.globals,'merged_constant_spans':[{'address':hex(a),'bytes':len(d),'sha256':hashlib.sha256(d).hexdigest()} for a,d in lower.constant_spans],'source_bytes':len(code),'source_sha256':hashlib.sha256(code).hexdigest(),'generator_sha256':sha(Path(__file__)),'shared_generator_sha256':sha(Path(__file__).with_name('radar_observation_lift.py')),'runtime_sha256':sha(ROOT/'fm-port/seeker-cm/radar_observation_machine.h'),'scope':'Complete current heightfield ray/cell/height/normal/quantized sample instruction bodies. Caller supplies explicit geometry configuration and uniform-zero compressed terrain. No analytic plane shortcut. Numerical equivalence and browser cost unverified until grouped checks.'}
 budget.json(out/'flat-world-lowering.json',report);print(json.dumps(report));return budget.finish()
if __name__=='__main__':raise SystemExit(main())
